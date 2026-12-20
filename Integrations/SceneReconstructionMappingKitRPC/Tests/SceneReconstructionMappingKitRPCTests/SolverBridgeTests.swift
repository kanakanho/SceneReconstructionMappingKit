import Foundation
import ImmersiveRPCKit
import SceneReconstructionMappingKit
import Testing
import simd

@testable import SceneReconstructionMappingKitRPC

/// `PeerCoordinateSolverRPCBridge` 用の疑似 ImmersiveRPCKit。全員宛ては ImmersiveRPCKit と同じく自端末のハンドラも呼ぶ
@MainActor
final class FakeSolverNetwork {
    final class Node: MeshSyncRPCTransport {
        unowned let network: FakeSolverNetwork
        let localPeerID: Int
        let handler = MeshSyncRPCHandler()
        var onConnectedPeersChange: (@MainActor ([Int]) -> Void)?

        init(network: FakeSolverNetwork, peerID: Int) {
            self.network = network
            localPeerID = peerID
        }

        var connectedPeerIDs: [Int] { network.nodes.keys.filter { $0 != localPeerID } }

        func broadcast(_ payload: MeshSyncRPCPayload) {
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
    private(set) var bridges: [Int: PeerCoordinateSolverRPCBridge] = [:]
    var unicasts = 0

    /// `patches` を持った端末が参加する
    func join(_ peerID: Int, patches: [MeshPatch]) -> PeerCoordinateSolverRPCBridge {
        let node = Node(network: self, peerID: peerID)
        nodes[peerID] = node
        let solver = PeerCoordinateSolver()
        for patch in patches { solver.updateLocalMesh(patch) }
        let bridge = PeerCoordinateSolverRPCBridge(solver: solver, transport: node, handler: node.handler)
        bridges[peerID] = bridge
        for (id, other) in nodes where id != peerID { other.onConnectedPeersChange?(other.connectedPeerIDs) }
        return bridge
    }

    func leave(_ peerID: Int) {
        nodes.removeValue(forKey: peerID)
        bridges.removeValue(forKey: peerID)?.detach()
        for node in nodes.values { node.onConnectedPeersChange?(node.connectedPeerIDs) }
    }

    func settle() async {
        while bridges.values.contains(where: \.solver.hasPendingMessages) {
            for bridge in bridges.values { await bridge.solver.waitForPendingMessages() }
        }
    }
}

@MainActor
@Suite("PeerCoordinateSolver のブリッジ")
struct SolverBridgeTests {
    @Test func joiningPeersExchangeMeshes() async throws {
        let network = FakeSolverNetwork()
        let a = network.join(1, patches: [samplePatch(), samplePatch(offset: 5)])
        let b = network.join(2, patches: [samplePatch(offset: 10)])
        await network.settle()
        // 後から来た b は自分のメッシュを全員に、先にいた a は b にだけ自分のメッシュを送る
        #expect(a.solver.remoteMaps["2"]?.patches.count == 1)
        #expect(b.solver.remoteMaps["1"]?.patches.count == 2)

        let c = network.join(3, patches: [samplePatch(offset: 20)])
        await network.settle()
        for bridge in [a, b, c] {
            #expect(bridge.solver.remoteMaps.count == 2)
            #expect(bridge.solver.remoteMaps[bridge.localPeerName] == nil)
        }
        #expect(c.solver.remoteMaps["1"]?.patches.count == 2)
        #expect(c.solver.remoteMaps["2"]?.patches.count == 1)

        // 差分は全員に届き、全量同期の頼み直しは起きない
        let unicastsBefore = network.unicasts
        a.solver.updateLocalMesh(samplePatch(offset: 30))
        a.solver.flushOutgoing()
        await network.settle()
        #expect(b.solver.remoteMaps["1"]?.patches.count == 3)
        #expect(c.solver.remoteMaps["1"]?.patches.count == 3)
        #expect(network.unicasts == unicastsBefore)
    }

    @Test func leavingPeerIsRemoved() async {
        let network = FakeSolverNetwork()
        let a = network.join(1, patches: [samplePatch()])
        _ = network.join(2, patches: [samplePatch(offset: 10)])
        await network.settle()
        var left: [Int] = []
        a.onPeerLeft = { left.append($0) }
        network.leave(2)
        #expect(left == [2])
        #expect(a.connectedPeerIDs.isEmpty)
        #expect(a.solver.remoteMaps["2"] == nil)
    }

    /// `RPCModel` をメインスレッド以外で作った場合などに、ハンドラがほかのスレッドから呼ばれても、メインスレッドで受け取る
    @Test func handlerCalledOffMainThread() async throws {
        let network = FakeSolverNetwork()
        let a = network.join(1, patches: [])
        let b = network.join(2, patches: [samplePatch()])
        await network.settle()
        #expect(a.solver.remoteMaps["2"]?.patches.count == 1)

        // b の差分を作り、ハンドラを別スレッドから呼ぶ
        let message = MeshSyncMessage(
            frameID: try #require(a.solver.remoteMaps["2"]?.frameID), isReferenceFrame: false, sequence: 1_000_000,
            isUnicast: true, payload: .patches([samplePatch(offset: 40)]))
        let payload = MeshSyncRPCPayload(sender: 2, target: 1, senderIsReference: false, data: try message.encoded())
        let handler = try #require(network.nodes[1]?.handler)
        // Thread は非同期の文脈から使えないので、同期関数の中で呼ぶ
        @Sendable func callOffMain() -> Bool {
            _ = MeshSyncEntity.UnicastMethod.mesh(payload).execute(on: handler)
            return Thread.isMainThread
        }
        let calledOnMain = await Task.detached { callOffMain() }.value
        #expect(!calledOnMain)
        let deadline = ContinuousClock.now + .seconds(5)
        while ContinuousClock.now < deadline, a.solver.remoteMaps["2"]?.patches.count != 2 {
            await a.solver.waitForPendingMessages()
            try await Task.sleep(for: .milliseconds(10))
        }
        #expect(a.solver.remoteMaps["2"]?.patches.count == 2)
        _ = b
    }
}
