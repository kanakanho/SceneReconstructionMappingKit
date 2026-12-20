import Foundation
import Testing
import simd

@testable import SceneReconstructionMappingKit

/// メモリ上でメッセージを配る疑似ネットワーク
@MainActor
final class TestNetwork {
    private(set) var spaces: [String: SharedCoordinateSpace] = [:]
    /// 送られたメッセージ（送り手、宛先、中身）
    private(set) var log: [(from: String, destination: MeshSyncDestination, data: Data)] = []

    /// `from` が送った全量同期の要求の数
    func fullSyncRequestCount(from name: String) throws -> Int {
        try log.filter { $0.from == name }.count {
            if case .fullSyncRequest = try MeshSyncMessage(data: $0.data).payload { true } else { false }
        }
    }

    func join(_ name: String, role: SharedCoordinateSpace.Role) -> SharedCoordinateSpace {
        let space = SharedCoordinateSpace(role: role)
        space.send = { [unowned self] data, destination in
            self.log.append((name, destination, data))
            switch destination {
            case .broadcast:
                for (other, target) in self.spaces where other != name { target.receive(data, from: name) }
            case .peer(let other):
                self.spaces[other]?.receive(data, from: name)
            }
        }
        spaces[name] = space
        return space
    }

    /// 全員の送受信が落ち着くまで待つ（返信がさらに返信を生むので、何も残らなくなるまで繰り返す）
    func settle() async {
        while spaces.values.contains(where: \.hasPendingMessages) {
            for space in spaces.values { await space.waitForPendingMessages() }
        }
    }

    /// 切断。残った全員に `removePeer` を伝える
    func leave(_ name: String) {
        spaces.removeValue(forKey: name)
        for space in spaces.values { space.removePeer(name) }
    }
}

@MainActor
@Suite("複数人・ホストの引き継ぎ")
struct HandoverTests {
    let room = SyntheticRoom.make()

    /// 端末 `referenceFromLocal = truth` から見た部屋を、1.5m 四方のパッチに分けて登録する
    func scan(_ space: SharedCoordinateSpace, truth: simd_float4x4, seed: UInt64) {
        let cloud = SyntheticRoom.addNoise(room.transformed(by: truth.rigidInverse), sigma: 0.01, seed: seed)
        var groups: [SIMD2<Int>: [SurfacePoint]] = [:]
        for p in cloud.points {
            groups[SIMD2(Int((p.position.x / 1.5).rounded(.down)), Int((p.position.z / 1.5).rounded(.down))), default: []].append(p)
        }
        for points in groups.values {
            space.updateLocalMesh(MeshPatch(id: UUID(), originFromAnchor: matrix_identity_float4x4, localPoints: points))
        }
    }

    func error(_ space: SharedCoordinateSpace, _ truth: simd_float4x4) throws -> Float {
        let estimate = try #require(space.estimatedReferenceFromLocal)
        return PoseDifference.maximumDisplacement(from: estimate, to: truth, at: room.transformed(by: truth.rigidInverse).probePoints)
    }

    let truthA = simd_float4x4(yaw: 37 * .pi / 180, translation: SIMD3(1.3, -0.4, -2.1))
    let truthB = simd_float4x4(yaw: -70 * .pi / 180, translation: SIMD3(-2.0, 0.3, 1.1))
    let truthC = simd_float4x4(yaw: 150 * .pi / 180, translation: SIMD3(0.4, 0.1, 3.0))

    @Test("1 対 1 の全量同期で、ほかの追従端末に取りこぼしが起きない")
    func unicastFullSyncDoesNotCascade() async throws {
        let network = TestNetwork()
        let host = network.join("H", role: .reference)
        let a = network.join("A", role: .follower(referencePeer: "H"))
        let b = network.join("B", role: .follower(referencePeer: "H"))
        // 頼み直しの間隔の制限で連鎖が隠れないようにする
        for space in [a, b] { space.fullSyncRequestInterval = .zero }
        scan(host, truth: matrix_identity_float4x4, seed: 1)
        host.flushOutgoing()
        await network.settle()
        let patchCount = host.localMap.patches.count
        #expect(a.remoteMaps["H"]?.patches.count == patchCount)
        #expect(b.remoteMaps["H"]?.patches.count == patchCount)
        // 初めて受け取ったときに、それぞれ 1 回ずつ全量同期を頼んでいる
        let initialA = try network.fullSyncRequestCount(from: "A")
        let initialB = try network.fullSyncRequestCount(from: "B")

        // A だけが全量同期を頼む。その間に、ホストのメッシュが 1 枚更新される
        let updated = MeshPatch(
            id: UUID(), originFromAnchor: simd_float4x4(yaw: 0, translation: SIMD3(0, 3, 0)),
            localPoints: [SurfacePoint(position: .zero, normal: SIMD3(0, 1, 0))])
        host.updateLocalMesh(updated)
        a.requestFullSync(from: "H")
        await network.settle()
        // 返信は A だけに届く。溜まっていた更新は B 向けに残っている
        #expect(a.remoteMaps["H"]?.patches[updated.id] != nil)
        #expect(b.remoteMaps["H"]?.patches[updated.id] == nil)

        host.flushOutgoing()
        await network.settle()
        #expect(b.remoteMaps["H"]?.patches[updated.id] != nil)
        #expect(a.remoteMaps["H"]?.patches.count == patchCount + 1)

        // A の 1 回以外に全量同期の要求は出ていない（B は番号の飛びを検出しない）
        #expect(try network.fullSyncRequestCount(from: "A") == initialA + 1)
        #expect(try network.fullSyncRequestCount(from: "B") == initialB)
    }

    @Test("古いメッセージや重複したメッセージは捨てる")
    func staleMessagesAreIgnored() async throws {
        let frame = UUID()
        let follower = SharedCoordinateSpace(role: .follower(referencePeer: "H"))
        var requests = 0
        follower.send = { data, _ in
            if case .fullSyncRequest = try? MeshSyncMessage(data: data).payload { requests += 1 }
        }
        let first = MeshPatch(id: UUID(), originFromAnchor: matrix_identity_float4x4, localPoints: [SurfacePoint(position: .zero, normal: SIMD3(0, 1, 0))])
        var moved = first
        moved.originFromAnchor = simd_float4x4(yaw: 0, translation: SIMD3(1, 0, 0))
        follower.receive(MeshSyncMessage(frameID: frame, isReferenceFrame: true, sequence: 1, payload: .inventory([first.id])), from: "H")
        follower.receive(MeshSyncMessage(frameID: frame, isReferenceFrame: true, sequence: 2, payload: .patches([moved])), from: "H")
        // 遅れて届いた古い内容と、重複
        follower.receive(MeshSyncMessage(frameID: frame, isReferenceFrame: true, sequence: 1, payload: .patches([first])), from: "H")
        follower.receive(MeshSyncMessage(frameID: frame, isReferenceFrame: true, sequence: 2, payload: .patches([moved])), from: "H")
        #expect(follower.remoteMaps["H"]?.patches[first.id]?.originFromAnchor == moved.originFromAnchor)
        #expect(requests == 0)
        // 本当の取りこぼしは検出する
        follower.receive(MeshSyncMessage(frameID: frame, isReferenceFrame: true, sequence: 4, payload: .removals([])), from: "H")
        await follower.waitForPendingMessages()
        #expect(requests == 1)
    }

    @Test("3 台が同じ共有座標にそろい、ホストが抜けても引き継げる")
    func handover() async throws {
        let network = TestNetwork()
        let host = network.join("H", role: .reference)
        let a = network.join("A", role: .follower(referencePeer: "H"))
        let b = network.join("B", role: .follower(referencePeer: "H"))
        scan(host, truth: matrix_identity_float4x4, seed: 1)
        scan(a, truth: truthA, seed: 2)
        scan(b, truth: truthB, seed: 3)
        for space in [host, a, b] { space.flushOutgoing() }
        await network.settle()
        // ゲストは自分のメッシュを配信しない
        #expect(host.remoteMaps.isEmpty)
        #expect(a.remoteMaps["B"] == nil)

        #expect(await a.alignNow() == .initialized)
        #expect(await b.alignNow() == .initialized)
        #expect(try error(a, truthA) < 0.03)
        #expect(try error(b, truthB) < 0.03)
        let sharedFrame = try #require(host.sharedFrameID)
        #expect(a.sharedFrameID == sharedFrame && b.sharedFrameID == sharedFrame)

        // A と B の間でも共有座標の点は同じ物理位置になる
        let p = SIMD3<Float>(2, 1, 2)
        let inA = try #require(a.convertToLocal(point: p, using: .estimated))
        let inB = try #require(b.convertToLocal(point: p, using: .estimated))
        #expect(simd_distance(truthA.transformPoint(inA), truthB.transformPoint(inB)) < 0.04)

        // ホストが抜ける → A が引き継ぎ、B は A を参照する
        network.leave("H")
        let estimateA = try #require(a.estimatedReferenceFromLocal)
        let estimateB = try #require(b.estimatedReferenceFromLocal)
        #expect(a.promoteToReference())
        b.followReference("A")
        await network.settle()
        #expect(a.role == .reference && a.sharedFrameID == sharedFrame)
        #expect(a.estimatedReferenceFromLocal == estimateA)  // A のコンテンツは動かない
        #expect(b.estimatedReferenceFromLocal == estimateB)  // B も引き継いだだけでは動かない
        #expect(b.sharedFrameID == sharedFrame)
        #expect(b.remoteMaps["A"]?.isReferenceFrame == true)

        // B は A のメッシュ（共有座標）で補正を続けられる
        #expect(await b.alignNow() == .fused)
        #expect(try error(b, truthB) < 0.04)

        // ホストが抜けた後に C が参加しても、元の共有座標にそろう
        let c = network.join("C", role: .follower(referencePeer: "A"))
        scan(c, truth: truthC, seed: 4)
        // A のメッシュを持っていないので、最初の alignNow は全量同期を頼むだけ
        #expect(await c.alignNow() == nil)
        await network.settle()
        #expect(await c.alignNow() == .initialized)
        #expect(c.sharedFrameID == sharedFrame)
        #expect(try error(c, truthC) < 0.05)
    }

    @Test("表示用の変換は別スレッドから進められる")
    func presentationFromBackgroundThread() async throws {
        let network = TestNetwork()
        let host = network.join("H", role: .reference)
        let a = network.join("A", role: .follower(referencePeer: "H"))
        scan(host, truth: matrix_identity_float4x4, seed: 1)
        scan(a, truth: truthA, seed: 2)
        host.sendFullSync()
        await network.settle()
        #expect(await a.alignNow() == .initialized)

        // 描画スレッドを模擬: メインスレッド外で毎フレーム進めながら、メインスレッドで補正を続ける
        let presentation = a.presentation
        let render = Task.detached {
            var last = presentation.current
            for _ in 0..<300 {
                last = presentation.advance(deltaTime: 1.0 / 90)
                try? await Task.sleep(for: .milliseconds(1))
            }
            return last
        }
        for _ in 0..<3 { await a.alignNow() }
        let snapshot = await render.value
        let estimate = try #require(a.estimatedReferenceFromLocal)
        #expect(PoseDifference(from: snapshot.referenceFromLocal, to: estimate, pivot: .zero).displacement < 0.01)
    }

    @Test("位置合わせ前の端末は引き継げない")
    func cannotPromoteWithoutAlignment() {
        let network = TestNetwork()
        _ = network.join("H", role: .reference)
        let a = network.join("A", role: .follower(referencePeer: "H"))
        #expect(!a.promoteToReference())
        #expect(a.role == .follower(referencePeer: "H"))
    }

    @Test("ホストが ARKit セッションを開き直すと、追従端末はリセットされる")
    func hostSessionRestart() async throws {
        let network = TestNetwork()
        let host = network.join("H", role: .reference)
        let a = network.join("A", role: .follower(referencePeer: "H"))
        scan(host, truth: matrix_identity_float4x4, seed: 1)
        scan(a, truth: truthA, seed: 2)
        host.sendFullSync()
        await network.settle()
        #expect(await a.alignNow() == .initialized)

        var notified = false
        a.onReferenceSessionChanged = { notified = true }
        host.beginLocalSession()
        scan(host, truth: matrix_identity_float4x4, seed: 5)
        host.sendFullSync()
        await network.settle()
        #expect(notified)
        #expect(!a.isAligned)
        #expect(await a.alignNow() == .initialized)
        #expect(a.sharedFrameID == host.sharedFrameID)
    }
}
