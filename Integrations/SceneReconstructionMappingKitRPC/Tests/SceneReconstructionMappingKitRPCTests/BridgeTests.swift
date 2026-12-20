import Foundation
import ImmersiveRPCKit
import SceneReconstructionMappingKit
import Testing
import simd

@testable import SceneReconstructionMappingKitRPC

/// メモリ上の疑似 ImmersiveRPCKit。全員宛ては ImmersiveRPCKit と同じく自端末のハンドラも呼ぶ
@MainActor
final class FakeNetwork {
    final class Node: MeshSyncRPCTransport {
        unowned let network: FakeNetwork
        let localPeerID: Int
        let handler = MeshSyncRPCHandler()
        var onConnectedPeersChange: (@MainActor ([Int]) -> Void)?

        init(network: FakeNetwork, peerID: Int) {
            self.network = network
            localPeerID = peerID
        }

        var connectedPeerIDs: [Int] { network.nodes.keys.filter { $0 != localPeerID } }

        func broadcast(_ payload: MeshSyncRPCPayload) {
            network.broadcasts += 1
            // RPCModel.run(syncAll:) はローカルでも実行する
            _ = MeshSyncEntity.BroadcastMethod.mesh(payload).execute(on: handler)
            for (id, node) in network.nodes where id != localPeerID {
                _ = MeshSyncEntity.BroadcastMethod.mesh(payload).execute(on: node.handler)
            }
        }

        func send(_ payload: MeshSyncRPCPayload, to peerID: Int) {
            network.unicasts += 1
            guard let node = network.nodes[peerID] else { return }
            _ = MeshSyncEntity.UnicastMethod.mesh(payload).execute(on: node.handler)
        }
    }

    private(set) var nodes: [Int: Node] = [:]
    private(set) var bridges: [Int: SharedCoordinateSpaceRPCBridge] = [:]
    var broadcasts = 0
    var unicasts = 0

    func join(_ peerID: Int, role: SharedCoordinateSpace.Role, configuration: SharedCoordinateSpaceRPCBridge.Configuration = .init())
        -> SharedCoordinateSpaceRPCBridge
    {
        let node = Node(network: self, peerID: peerID)
        nodes[peerID] = node
        let bridge = SharedCoordinateSpaceRPCBridge(
            space: SharedCoordinateSpace(role: role),
            transport: node,
            handler: node.handler,
            configuration: configuration
        )
        bridges[peerID] = bridge
        notifyMembership()
        return bridge
    }

    func leave(_ peerID: Int) {
        nodes.removeValue(forKey: peerID)
        bridges.removeValue(forKey: peerID)?.detach()
        notifyMembership()
    }

    private func notifyMembership() {
        for node in nodes.values { node.onConnectedPeersChange?(node.connectedPeerIDs) }
    }

    /// 全員の送受信が落ち着くまで待つ
    func settle() async {
        while bridges.values.contains(where: \.space.hasPendingMessages) {
            for bridge in bridges.values { await bridge.space.waitForPendingMessages() }
        }
    }
}

@MainActor
func samplePatch(offset: Float = 0) -> MeshPatch {
    let points = (0..<50).map { i in
        SurfacePoint(position: SIMD3(Float(i) * 0.1 + offset, 0, 0), normal: SIMD3(0, 1, 0))
    }
    return MeshPatch(id: UUID(), originFromAnchor: matrix_identity_float4x4, localPoints: points)
}

@Suite("端末の名前")
struct PeerNameTests {
    @Test func roundTrip() {
        for id in [0, 1, -42, Int.max, Int.min] {
            let name = SharedCoordinateSpaceRPCBridge.peerName(for: id)
            #expect(SharedCoordinateSpaceRPCBridge.peerID(for: name) == id)
        }
    }

    @Test func unknownNameHasNoPeerID() {
        #expect(SharedCoordinateSpaceRPCBridge.peerID(for: SharedCoordinateSpaceRPCBridge.unknownPeerName) == nil)
        #expect(SharedCoordinateSpaceRPCBridge.peerID(for: "host") == nil)
    }

    @Test func smallestPeerID() {
        #expect(SharedCoordinateSpaceRPCBridge.smallestPeerID(in: [5, -3, 9]) == -3)
        #expect(SharedCoordinateSpaceRPCBridge.smallestPeerID(in: []) == nil)
    }
}

@Suite("ペイロード")
struct PayloadTests {
    /// ImmersiveRPCKit と同じく JSON で往復できる
    @Test func jsonRoundTrip() throws {
        let payload = MeshSyncRPCPayload(sender: 7, target: 3, senderIsReference: true, data: Data((0..<255).map { UInt8($0) }))
        let method = MeshSyncEntity.UnicastMethod.mesh(payload)
        let decoded = try JSONDecoder().decode(MeshSyncEntity.UnicastMethod.self, from: JSONEncoder().encode(method))
        guard case .mesh(let restored) = decoded else {
            Issue.record("decode failed")
            return
        }
        #expect(restored == payload)
    }
}

@MainActor
@Suite("ルーティング")
struct RoutingTests {
    @Test func hostMeshReachesFollower() async throws {
        let network = FakeNetwork()
        let host = network.join(1, role: .reference)
        let follower = network.join(2, role: .follower(referencePeer: SharedCoordinateSpaceRPCBridge.peerName(for: 1)))

        host.space.updateLocalMesh(samplePatch())
        host.space.flushOutgoing()
        await network.settle()

        let map = try #require(follower.space.remoteMaps["1"])
        #expect(map.patches.count == 1)
        #expect(map.isReferenceFrame)
        // 自分発のメッセージは自分の remoteMaps に入らない
        #expect(host.space.remoteMaps.isEmpty)
    }

    @Test func unicastForOtherPeerIsIgnored() async {
        var configuration = SharedCoordinateSpaceRPCBridge.Configuration()
        configuration.sendsFullSyncToNewPeers = false
        let network = FakeNetwork()
        _ = network.join(1, role: .reference, configuration: configuration)
        let other = network.join(3, role: .follower(referencePeer: "1"), configuration: configuration)
        await network.settle()
        #expect(other.space.remoteMaps.isEmpty)
        let data = try! MeshSyncMessage(frameID: UUID(), isReferenceFrame: true, sequence: 1, payload: .inventory([])).encoded()

        // 宛先が 2 のメッセージが（通信路の誤配などで）3 に届いても無視する
        _ = network.nodes[3]!.handler.handle(MeshSyncRPCPayload(sender: 1, target: 2, senderIsReference: true, data: data))
        await network.settle()
        #expect(other.space.remoteMaps.isEmpty)

        _ = network.nodes[3]!.handler.handle(MeshSyncRPCPayload(sender: 1, target: 3, senderIsReference: true, data: data))
        await network.settle()
        #expect(other.space.remoteMaps["1"] != nil)
    }

    /// 途中参加: ホストを知らない端末が、ホストからの全量同期でホストを知り、メッシュを受け取る
    @Test func lateJoinerLearnsHost() async throws {
        let network = FakeNetwork()
        let host = network.join(10, role: .reference)
        host.space.updateLocalMesh(samplePatch())
        host.space.updateLocalMesh(samplePatch(offset: 10))
        host.space.flushOutgoing()
        await network.settle()

        let joiner = network.join(20, role: .follower(referencePeer: SharedCoordinateSpaceRPCBridge.unknownPeerName))
        await network.settle()

        #expect(joiner.space.role == .follower(referencePeer: "10"))
        #expect(joiner.referencePeerID == 10)
        #expect(try #require(joiner.space.remoteMaps["10"]).patches.count == 2)
    }

    /// 追従端末が 2 台以上いても、全量同期の返信で番号が飛ばず、要求が連鎖しない
    @Test func fullSyncDoesNotCascadeWithManyFollowers() async {
        let network = FakeNetwork()
        let host = network.join(1, role: .reference)
        let a = network.join(2, role: .follower(referencePeer: "1"))
        let b = network.join(3, role: .follower(referencePeer: "1"))
        host.space.updateLocalMesh(samplePatch())
        host.space.flushOutgoing()
        await network.settle()

        // a だけが全量同期を頼む
        a.space.requestFullSync(from: "1")
        await network.settle()
        // 返信は a だけに 1 対 1 で届く
        #expect(a.space.remoteMaps["1"]?.patches.count == 1)
        let unicastsBefore = network.unicasts

        // 次の差分で b が取りこぼしと誤認しない（全量同期を頼まない）
        host.space.updateLocalMesh(samplePatch(offset: 5))
        host.space.flushOutgoing()
        await network.settle()

        #expect(network.unicasts == unicastsBefore)
        #expect(b.space.remoteMaps["1"]?.patches.count == 2)
        #expect(a.space.remoteMaps["1"]?.patches.count == 2)
    }

}

@MainActor
@Suite("接続・切断とホストの引き継ぎ")
struct MembershipTests {
    @Test func joinAndLeaveCallbacks() {
        let network = FakeNetwork()
        let host = network.join(1, role: .reference)
        var joined: [Int] = []
        var left: [Int] = []
        host.onPeerJoined = { joined.append($0) }
        host.onPeerLeft = { left.append($0) }

        _ = network.join(2, role: .follower(referencePeer: "1"))
        _ = network.join(3, role: .follower(referencePeer: "1"))
        network.leave(2)

        #expect(joined == [2, 3])
        #expect(left == [2])
        #expect(host.connectedPeerIDs == [3])
    }

    @Test func disconnectedPeerIsRemoved() async {
        let network = FakeNetwork()
        let host = network.join(1, role: .reference)
        let follower = network.join(2, role: .follower(referencePeer: "1"))
        host.space.updateLocalMesh(samplePatch())
        host.space.flushOutgoing()
        await network.settle()
        #expect(follower.space.remoteMaps["1"] != nil)

        // ホストが抜け、残りが 1 台。位置合わせが済んでいないので引き継げない
        var failed = false
        follower.onHandoverFailed = { failed = true }
        network.leave(1)
        #expect(follower.space.remoteMaps["1"] == nil)
        #expect(failed)
    }

    /// ホストが抜けたら、残った端末のうち Peer ID が最小の端末をホストとして参照し直す
    @Test func followersSwitchToSmallestRemainingPeer() {
        let network = FakeNetwork()
        _ = network.join(1, role: .reference)
        let b = network.join(5, role: .follower(referencePeer: "1"))
        let c = network.join(9, role: .follower(referencePeer: "1"))

        network.leave(1)

        // 5 は位置合わせが済んでいないので昇格できないが、9 は 5 を参照する
        #expect(c.space.role == .follower(referencePeer: "5"))
        #expect(b.space.role == .follower(referencePeer: "1"))
    }

    @Test func manualPolicyDoesNothing() {
        var configuration = SharedCoordinateSpaceRPCBridge.Configuration()
        configuration.handoverPolicy = .manual
        let network = FakeNetwork()
        _ = network.join(1, role: .reference, configuration: configuration)
        let b = network.join(5, role: .follower(referencePeer: "1"), configuration: configuration)
        _ = network.join(9, role: .follower(referencePeer: "1"), configuration: configuration)

        network.leave(1)
        #expect(b.space.role == .follower(referencePeer: "1"))
        #expect(b.handOver(to: 9))
        #expect(b.space.role == .follower(referencePeer: "9"))
    }

    @Test func customPolicyReceivesCandidates() {
        var configuration = SharedCoordinateSpaceRPCBridge.Configuration()
        var seen: [Int] = []
        configuration.handoverPolicy = .custom { candidates in
            seen = candidates
            return candidates.max()
        }
        let network = FakeNetwork()
        _ = network.join(1, role: .reference)
        let b = network.join(5, role: .follower(referencePeer: "1"), configuration: configuration)
        _ = network.join(9, role: .follower(referencePeer: "1"))

        network.leave(1)
        #expect(seen == [5, 9])
        #expect(b.space.role == .follower(referencePeer: "9"))
    }
}
