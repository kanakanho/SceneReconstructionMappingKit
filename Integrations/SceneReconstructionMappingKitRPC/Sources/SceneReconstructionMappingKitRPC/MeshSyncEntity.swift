//
//  MeshSyncEntity.swift
//  SceneReconstructionMappingKitRPC
//

import Foundation
import ImmersiveRPCKit

/// ImmersiveRPCKit で送る、メッシュ同期の 1 メッセージ分の中身。
///
/// `data` は `SharedCoordinateSpace.send` が渡すバイト列（`MeshSyncMessage.encoded()`、LZFSE 圧縮済み）をそのまま入れる。
/// ImmersiveRPCKit は JSON で送るので、`data` は Base64 になり約 4/3 倍の大きさになる。
public struct MeshSyncRPCPayload: Codable, Sendable, Equatable {
    /// 送り手の Peer ID（ImmersiveRPCKit の `mcPeerIDUUIDWrapper.mine.hash`）。
    /// ImmersiveRPCKit はハンドラに送り手を渡さないので、中身に入れて送る
    public var sender: Int
    /// 1 対 1 で送るときの宛先の Peer ID。全員宛てなら `nil`
    public var target: Int?
    /// 送った時点で送り手が基準端末（ホスト）だった。途中参加した端末がホストを知るのに使う
    public var senderIsReference: Bool
    /// `MeshSyncMessage` を `encoded()` したバイト列
    public var data: Data

    public init(sender: Int, target: Int? = nil, senderIsReference: Bool, data: Data) {
        self.sender = sender
        self.target = target
        self.senderIsReference = senderIsReference
        self.data = data
    }
}

/// メッシュ同期のメッセージを運ぶ ImmersiveRPCKit の Entity。
///
/// - `BroadcastMethod.mesh`: 全員宛て（基準端末のメッシュの差分など）
/// - `UnicastMethod.mesh`: 1 対 1（全量同期の要求・返信）
///
/// 取りこぼしは受け手（`SharedCoordinateSpace` / `PeerCoordinateSolver`）が通し番号で検出して全量同期を頼み直す。
public struct MeshSyncEntity: RPCEntity {
    public static let codingKey = "sceneReconstructionMeshSync"

    public enum BroadcastMethod: RPCBroadcastMethod {
        public typealias Handler = MeshSyncRPCHandler
        case mesh(MeshSyncRPCPayload)

        public func execute(on handler: MeshSyncRPCHandler) -> RPCResult {
            switch self {
            case .mesh(let payload): return handler.handle(payload)
            }
        }
    }

    public enum UnicastMethod: RPCUnicastMethod {
        public typealias Handler = MeshSyncRPCHandler
        case mesh(MeshSyncRPCPayload)

        public func execute(on handler: MeshSyncRPCHandler) -> RPCResult {
            switch self {
            case .mesh(let payload): return handler.handle(payload)
            }
        }
    }
}

/// `MeshSyncEntity` のハンドラ。受け取ったメッセージをブリッジ（`SharedCoordinateSpaceRPCBridge` / `PeerCoordinateSolverRPCBridge`）に渡すだけ。
///
/// `RPCModel` は初期化時に Entity の登録を求めるので、先にこのハンドラを作って登録し、
/// あとからブリッジに渡す。
///
/// ImmersiveRPCKit は、受け取ったリクエストを `RPCModel` を作ったアクター上で処理する。
/// SwiftUI から作ればメインスレッドで呼ばれ、その場でブリッジに渡す。
/// それ以外のスレッドで呼ばれたら、メインスレッドに渡し直す（届いた順は保たれない場合があるが、取りこぼしと同じく通し番号で検出される）。
///
/// ```swift
/// let meshSyncHandler = MeshSyncRPCHandler()
/// let rpcModel = RPCModel(..., entities: [meshSyncHandler.registration])
/// let bridge = SharedCoordinateSpaceRPCBridge(space: space, rpcModel: rpcModel, handler: meshSyncHandler)
/// ```
@MainActor
public final class MeshSyncRPCHandler {
    /// ブリッジが設定する受け口。未設定のあいだに届いたメッセージは捨てる
    var onPayload: (@MainActor (MeshSyncRPCPayload) -> Void)?

    public init() {}

    /// `RPCModel(entities:)` に渡す登録エントリ
    public var registration: RPCEntityRegistration<MeshSyncEntity> {
        RPCEntityRegistration<MeshSyncEntity>(handler: self)
    }

    /// 常に成功を返す。失敗を返すと、ImmersiveRPCKit は `run(syncAll:)` のローカル実行が失敗したとみなして送信をやめ、
    /// 受信側ではエラーを送り返すため
    nonisolated func handle(_ payload: MeshSyncRPCPayload) -> RPCResult {
        if Thread.isMainThread {
            MainActor.assumeIsolated { onPayload?(payload) }
        } else {
            Task { @MainActor in self.onPayload?(payload) }
        }
        return RPCResult()
    }
}
