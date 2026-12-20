import Foundation
import Testing
import simd

@testable import SceneReconstructionMappingKit

/// メモリ上でメッセージを配る疑似ネットワーク（`PeerCoordinateSolver` 用）
@MainActor
final class PeerTestNetwork {
    private(set) var solvers: [String: PeerCoordinateSolver] = [:]

    func join(_ name: String) -> PeerCoordinateSolver {
        let solver = PeerCoordinateSolver()
        solver.send = { [unowned self] data, destination in
            switch destination {
            case .broadcast:
                for (other, target) in self.solvers where other != name { target.receive(data, from: name) }
            case .peer(let other):
                self.solvers[other]?.receive(data, from: name)
            }
        }
        solvers[name] = solver
        return solver
    }

    func settle() async {
        while solvers.values.contains(where: \.hasPendingMessages) {
            for solver in solvers.values { await solver.waitForPendingMessages() }
        }
    }
}

@MainActor
@Suite("端末間の変換")
struct PeerCoordinateSolverTests {
    let room = SyntheticRoom.make()

    /// 部屋の座標 ← 端末の座標
    let truths: [String: simd_float4x4] = [
        "A": simd_float4x4(yaw: 37 * .pi / 180, translation: SIMD3(1.3, -0.4, -2.1)),
        "B": simd_float4x4(yaw: -70 * .pi / 180, translation: SIMD3(-2.0, 0.3, 1.1)),
        "C": simd_float4x4(yaw: 150 * .pi / 180, translation: SIMD3(0.4, 0.1, 3.0)),
    ]

    func scan(_ solver: PeerCoordinateSolver, _ name: String, seed: UInt64) {
        let truth = truths[name]!
        let cloud = SyntheticRoom.addNoise(room.transformed(by: truth.rigidInverse), sigma: 0.01, seed: seed)
        var groups: [SIMD2<Int>: [SurfacePoint]] = [:]
        for p in cloud.points {
            groups[SIMD2(Int((p.position.x / 1.5).rounded(.down)), Int((p.position.z / 1.5).rounded(.down))), default: []].append(p)
        }
        for points in groups.values {
            solver.updateLocalMesh(MeshPatch(id: UUID(), originFromAnchor: matrix_identity_float4x4, localPoints: points))
        }
    }

    /// 正しい「相手 → 自端末」
    func truth(local: String, peer: String) -> simd_float4x4 {
        truths[local]!.rigidInverse * truths[peer]!
    }

    /// 推定値の誤差（相手の座標の部屋の点を、自端末の座標に直したときの最大のずれ）
    func error(_ solver: PeerCoordinateSolver, local: String, peer: String) throws -> Float {
        let estimate = try #require(solver.localFromPeer(peer, using: .estimated))
        let points = room.transformed(by: truths[peer]!.rigidInverse).probePoints
        return PoseDifference.maximumDisplacement(from: estimate, to: truth(local: local, peer: peer), at: points)
    }

    func makeNetwork() async -> (PeerTestNetwork, [String: PeerCoordinateSolver]) {
        let network = PeerTestNetwork()
        var solvers: [String: PeerCoordinateSolver] = [:]
        for (i, name) in ["A", "B", "C"].enumerated() {
            let solver = network.join(name)
            scan(solver, name, seed: UInt64(i + 1))
            solvers[name] = solver
        }
        for solver in solvers.values { solver.flushOutgoing() }
        await network.settle()
        return (network, solvers)
    }

    @Test("ホストなしで、全員が全員との変換を推定できる")
    func pairwiseAlignment() async throws {
        let (_, solvers) = await makeNetwork()
        for (local, solver) in solvers {
            #expect(Set(solver.remoteMaps.keys) == Set(solvers.keys).subtracting([local]))
            for peer in solvers.keys where peer != local {
                #expect(await solver.align(with: peer) == .initialized)
                #expect(try error(solver, local: local, peer: peer) < 0.03)
                #expect(solver.alignments[peer]?.status == .tracking)
            }
        }
    }

    @Test("持ち主の座標で置いたコンテンツが、ほかの端末でも同じ物理位置に出る")
    func ownerFrameContent() async throws {
        let (_, solvers) = await makeNetwork()
        for local in ["A", "C"] { #expect(await solvers[local]!.align(with: "B") == .initialized) }

        // B が自端末の座標で置いた点
        let placedByB = SIMD3<Float>(0.5, 1.2, -0.8)
        let physical = truths["B"]!.transformPoint(placedByB)
        for local in ["A", "C"] {
            let shown = try #require(solvers[local]!.convert(point: placedByB, fromPeer: "B"))
            #expect(simd_distance(truths[local]!.transformPoint(shown), physical) < 0.03)
            // 逆向きの変換で元に戻る
            let back = try #require(solvers[local]!.convert(point: shown, toPeer: "B"))
            #expect(simd_distance(back, placedByB) < 1e-4)
        }
    }

    @Test("継続的な処理を始めなければ、頼まれるまで位置合わせしない")
    func onDemandOnly() async throws {
        let (_, solvers) = await makeNetwork()
        let a = solvers["A"]!
        #expect(a.alignments.isEmpty)
        #expect(a.localFromPeer("B") == nil)
        await a.refineAll()
        #expect(Set(a.alignments.keys) == ["B", "C"])
        #expect(try error(a, local: "A", peer: "B") < 0.03)
        #expect(try error(a, local: "A", peer: "C") < 0.03)
        // 表示用の変換は初回に即座に合う
        let presented = try #require(a.presentation.current.localFromPeer["C"])
        #expect(presented == a.localFromPeer("C", using: .estimated))
    }

    @Test("startRefinement() で、全員との変換が自動で決まる")
    func continuousRefinement() async throws {
        let (_, solvers) = await makeNetwork()
        let a = solvers["A"]!
        a.configuration.refinementInterval = .milliseconds(20)
        a.startRefinement()
        defer { a.stop() }
        let deadline = ContinuousClock.now + .seconds(20)
        while ContinuousClock.now < deadline, a.alignments.values.filter({ $0.status == .tracking }).count < 2 {
            try await Task.sleep(for: .milliseconds(20))
        }
        #expect(try error(a, local: "A", peer: "B") < 0.03)
        #expect(try error(a, local: "A", peer: "C") < 0.03)
    }

    @Test("相手がセッションを開き直したら、その相手の推定値だけリセットされる")
    func peerSessionRestart() async throws {
        let (network, solvers) = await makeNetwork()
        let a = solvers["A"]!
        await a.refineAll()
        var changed: [String] = []
        a.onPeerSessionChanged = { changed.append($0) }

        let b = solvers["B"]!
        b.beginLocalSession()
        scan(b, "B", seed: 9)
        b.flushOutgoing()
        await network.settle()

        #expect(changed == ["B"])
        #expect(a.localFromPeer("B") == nil)
        #expect(a.localFromPeer("C") != nil)
        // 新しいメッシュで合わせ直せる
        #expect(await a.align(with: "B") == .initialized)
        #expect(try error(a, local: "A", peer: "B") < 0.03)
    }

    @Test("抜けた相手の変換は、既定では残る")
    func removePeerKeepsAlignment() async throws {
        let (_, solvers) = await makeNetwork()
        let a = solvers["A"]!
        await a.refineAll()
        let before = try #require(a.localFromPeer("B"))
        a.removePeer("B")
        #expect(a.remoteMaps["B"] == nil)
        #expect(a.localFromPeer("B") == before)
        a.removePeer("C", keepsAlignment: false)
        #expect(a.localFromPeer("C") == nil)
        #expect(a.alignments["C"] == nil)
    }

    @Test("補正は表示側でゆっくり反映される（描画スレッドから進められる）")
    func presentationSmoothing() async throws {
        let (_, solvers) = await makeNetwork()
        let a = solvers["A"]!
        #expect(await a.align(with: "B") == .initialized)
        let start = try #require(a.localFromPeer("B"))
        // 4 cm ずれた近似値から合わせ直すと、推定値は正解に戻るが、表示は少しずつ動く
        let offset = simd_float4x4(yaw: 0, translation: SIMD3(0.04, 0, 0)) * start
        a.presentation.setTarget(offset.rigidInverse, for: "B", snaps: true)
        #expect(await a.align(with: "B", initialGuess: offset) != nil)
        let presentation = a.presentation
        let moved = await Task.detached {
            let first = presentation.advance(deltaTime: 1.0 / 90).localFromPeer["B"]!
            return simd_distance(first.translation, offset.translation)
        }.value
        #expect(moved > 0 && moved < 0.01)
    }
}
