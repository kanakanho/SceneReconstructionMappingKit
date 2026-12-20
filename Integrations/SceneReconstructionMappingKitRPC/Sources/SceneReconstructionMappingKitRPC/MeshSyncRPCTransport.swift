//
//  MeshSyncRPCTransport.swift
//  SceneReconstructionMappingKitRPC
//

import Foundation
import ImmersiveRPCKit
import Observation

/// ブリッジ（`SharedCoordinateSpaceRPCBridge` / `PeerCoordinateSolverRPCBridge`）が使う通信路。
///
/// 通常は `RPCModelMeshSyncTransport`（ImmersiveRPCKit の `RPCModel`）を使う。
/// テストや別の通信路では、この protocol に準拠したものを渡す。
@MainActor
public protocol MeshSyncRPCTransport: AnyObject {
    /// 自端末の Peer ID
    var localPeerID: Int { get }
    /// 通信できる相手の Peer ID
    var connectedPeerIDs: [Int] { get }
    /// `connectedPeerIDs` が変わったときに呼ばれる（ブリッジが設定する）
    var onConnectedPeersChange: (@MainActor ([Int]) -> Void)? { get set }
    /// 全員に送る
    func broadcast(_ payload: MeshSyncRPCPayload)
    /// `peerID` にだけ送る
    func send(_ payload: MeshSyncRPCPayload, to peerID: Int)
}

/// ImmersiveRPCKit の `RPCModel` を使う通信路。`RPCModel` はメインスレッド（SwiftUI など）で作ったものを渡す。
///
/// - 全員宛ては `run(syncAll:)` で送る。ImmersiveRPCKit の仕様で自端末のハンドラも呼ばれるが、ブリッジが自分発のメッセージを無視する
/// - 1 対 1 は `run(remoteOnly:)` で送る
/// - 接続・切断は `rpcModel.mcPeerIDUUIDWrapper.standby` の変化を Observation で監視して知らせる
///   （ImmersiveRPCKit には接続・切断のコールバックがないため）
@MainActor
public final class RPCModelMeshSyncTransport: MeshSyncRPCTransport {
    public let rpcModel: RPCModel
    public var onConnectedPeersChange: (@MainActor ([Int]) -> Void)?
    public private(set) var connectedPeerIDs: [Int] = []

    public init(rpcModel: RPCModel) {
        self.rpcModel = rpcModel
        observeConnectedPeers()
    }

    public var localPeerID: Int { rpcModel.mcPeerIDUUIDWrapper.mine.hash }

    public func broadcast(_ payload: MeshSyncRPCPayload) {
        rpcModel.run(syncAll: MeshSyncEntity.request(.mesh(payload)))
    }

    public func send(_ payload: MeshSyncRPCPayload, to peerID: Int) {
        rpcModel.run(remoteOnly: MeshSyncEntity.request(.mesh(payload), to: peerID))
    }

    /// `standby` を読み、次の変化で読み直すよう登録する（Observation の通知は 1 回きりなので毎回登録し直す）
    private func observeConnectedPeers() {
        let peers = withObservationTracking {
            rpcModel.mcPeerIDUUIDWrapper.standby.map(\.hash)
        } onChange: { [weak self] in
            // 通知は値が変わる直前に来るので、変わったあとに読み直す
            Task { @MainActor [weak self] in self?.connectedPeersDidChange() }
        }
        connectedPeerIDs = peers
    }

    private func connectedPeersDidChange() {
        let previous = connectedPeerIDs
        observeConnectedPeers()
        if previous != connectedPeerIDs { onConnectedPeersChange?(connectedPeerIDs) }
    }
}

/// ImmersiveRPCKit の Peer ID（`Int`）と、`SharedCoordinateSpace` / `PeerCoordinateSolver` が使う端末の名前（`String`）の対応
public enum MeshSyncPeerName {
    /// Peer ID に対応する端末の名前（10 進の文字列）
    public static func name(for peerID: Int) -> String {
        String(peerID)
    }

    /// 端末の名前に対応する Peer ID。`name(for:)` で作った名前でなければ `nil`
    public static func peerID(for name: String) -> Int? {
        Int(name)
    }
}
