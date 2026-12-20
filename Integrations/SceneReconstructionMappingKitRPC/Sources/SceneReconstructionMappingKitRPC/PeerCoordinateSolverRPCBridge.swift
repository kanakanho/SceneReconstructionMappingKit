//
//  PeerCoordinateSolverRPCBridge.swift
//  SceneReconstructionMappingKitRPC
//

import Foundation
import ImmersiveRPCKit
import Observation
import SceneReconstructionMappingKit
import simd

/// `PeerCoordinateSolver` の送受信を ImmersiveRPCKit につなぐ。
///
/// 作るだけで次のことを行う。
/// - `solver.send` を設定し、メッシュ同期のメッセージを `MeshSyncEntity` で送る
/// - 届いたメッセージを `solver.receive(_:from:)` に渡す
/// - ImmersiveRPCKit の Peer ID（`Int`）を端末の名前（`MeshSyncPeerName`）に直す
/// - 新しく接続した端末に、自端末のメッシュをすべて送る
/// - 切断した端末を `solver.removePeer(_:keepsAlignment:)` で取り除く
///
/// ホストも引き継ぎもない。位置合わせを継続するかどうかは `solver.startRefinement()` などで別に決める。
@MainActor
@Observable
public final class PeerCoordinateSolverRPCBridge {
    public struct Configuration {
        /// 新しく接続した端末に、自端末のメッシュをすべて 1 対 1 で送る
        public var sendsFullSyncToNewPeers = true
        /// 切断した端末を `solver.removePeer(_:keepsAlignment:)` で取り除く
        public var removesDisconnectedPeers = true
        /// 切断した端末との推定値を残す（その端末が置いたコンテンツを、最後の位置に表示し続ける）
        public var keepsAlignmentOfDisconnectedPeers = true

        public init() {}
    }

    public let solver: PeerCoordinateSolver
    @ObservationIgnored public let transport: any MeshSyncRPCTransport
    @ObservationIgnored public var configuration: Configuration

    /// 通信できる相手の Peer ID（小さい順）
    public private(set) var connectedPeerIDs: [Int] = []

    /// 端末が接続した
    @ObservationIgnored public var onPeerJoined: (@MainActor (_ peerID: Int) -> Void)?
    /// 端末が切断した（`removePeer` を済ませたあとに呼ばれる）
    @ObservationIgnored public var onPeerLeft: (@MainActor (_ peerID: Int) -> Void)?

    private let handler: MeshSyncRPCHandler

    /// ImmersiveRPCKit の `RPCModel` につなぐ。
    ///
    /// - Parameters:
    ///   - solver: つなぐ `PeerCoordinateSolver`。`send` はこのブリッジが上書きする
    ///   - rpcModel: `handler.registration` を `entities` に登録した `RPCModel`（メインスレッドで作ったもの）
    ///   - handler: `MeshSyncEntity` のハンドラ
    public convenience init(
        solver: PeerCoordinateSolver,
        rpcModel: RPCModel,
        handler: MeshSyncRPCHandler,
        configuration: Configuration = .init()
    ) {
        self.init(solver: solver, transport: RPCModelMeshSyncTransport(rpcModel: rpcModel), handler: handler, configuration: configuration)
    }

    /// 任意の通信路につなぐ（テストや、`RPCModel` を包んだ独自の通信路向け）
    public init(
        solver: PeerCoordinateSolver,
        transport: any MeshSyncRPCTransport,
        handler: MeshSyncRPCHandler,
        configuration: Configuration = .init()
    ) {
        self.solver = solver
        self.transport = transport
        self.handler = handler
        self.configuration = configuration
        connectedPeerIDs = transport.connectedPeerIDs.sorted()

        solver.send = { [weak self] data, destination in self?.send(data, to: destination) }
        handler.onPayload = { [weak self] payload in self?.handle(payload) }
        transport.onConnectedPeersChange = { [weak self] peers in self?.connectedPeersDidChange(peers) }

        // すでにつながっている端末にも、自端末のメッシュを知らせる
        if configuration.sendsFullSyncToNewPeers && !connectedPeerIDs.isEmpty {
            solver.sendFullSync(to: .broadcast)
        }
    }

    /// 送受信をやめる（`solver.send` などを外す）
    public func detach() {
        solver.send = nil
        handler.onPayload = nil
        transport.onConnectedPeersChange = nil
    }

    /// 自端末の Peer ID
    public var localPeerID: Int { transport.localPeerID }

    /// 自端末の名前
    public var localPeerName: String { MeshSyncPeerName.name(for: localPeerID) }

    /// `peerID` の端末の座標 → 自端末の座標（`solver.localFromPeer(_:using:)` を Peer ID で引く）
    public func localFromPeer(_ peerID: Int, using source: PeerCoordinateSolver.TransformSource = .presented) -> simd_float4x4? {
        solver.localFromPeer(MeshSyncPeerName.name(for: peerID), using: source)
    }

    // MARK: - 送信

    private func send(_ data: Data, to destination: MeshSyncDestination) {
        var payload = MeshSyncRPCPayload(sender: localPeerID, senderIsReference: false, data: data)
        switch destination {
        case .broadcast:
            guard !connectedPeerIDs.isEmpty else { return }
            transport.broadcast(payload)
        case .peer(let name):
            guard let peerID = MeshSyncPeerName.peerID(for: name) else { return }
            payload.target = peerID
            transport.send(payload, to: peerID)
        }
    }

    // MARK: - 受信

    func handle(_ payload: MeshSyncRPCPayload) {
        let local = localPeerID
        // ImmersiveRPCKit の run(syncAll:) は自端末のハンドラも呼ぶ
        guard payload.sender != local else { return }
        if let target = payload.target, target != local { return }
        solver.receive(payload.data, from: MeshSyncPeerName.name(for: payload.sender))
    }

    // MARK: - 接続・切断

    func connectedPeersDidChange(_ peers: [Int]) {
        let previous = Set(connectedPeerIDs)
        let current = Set(peers)
        connectedPeerIDs = current.sorted()

        let joined = current.subtracting(previous).sorted()
        if configuration.sendsFullSyncToNewPeers {
            // 1 対 1 の全量同期は通し番号を進めないので、ほかの端末には影響しない
            for peerID in joined { solver.sendFullSync(to: .peer(MeshSyncPeerName.name(for: peerID))) }
        }
        for peerID in joined { onPeerJoined?(peerID) }
        for peerID in previous.subtracting(current).sorted() {
            if configuration.removesDisconnectedPeers {
                solver.removePeer(MeshSyncPeerName.name(for: peerID), keepsAlignment: configuration.keepsAlignmentOfDisconnectedPeers)
            }
            onPeerLeft?(peerID)
        }
    }
}
