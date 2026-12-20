//
//  SharedCoordinateSpaceRPCBridge.swift
//  SceneReconstructionMappingKitRPC
//

import Foundation
import ImmersiveRPCKit
import Observation
import SceneReconstructionMappingKit

/// `SharedCoordinateSpace` の送受信を ImmersiveRPCKit につなぐ。
///
/// 作るだけで次のことを行う。
/// - `space.send` を設定し、メッシュ同期のメッセージを `MeshSyncEntity` で送る
/// - 届いたメッセージを `space.receive(_:from:)` に渡す
/// - ImmersiveRPCKit の Peer ID（`Int`）と、`SharedCoordinateSpace` が使う端末の名前（`String`）を対応させる（`peerName(for:)`）
/// - 切断した端末を `space.removePeer(_:)` で取り除く
/// - 参照中のホストが抜けたら、`Configuration.handoverPolicy` に従ってホストを引き継ぐ
/// - 途中参加した端末に、ホストが全量同期を送る
/// - ホストを知らない追従端末は、ホストから届いたメッセージを見て `followReference(_:)` する
///
/// 途中参加する端末は、ホストがまだわからなければ `.follower(referencePeer: SharedCoordinateSpaceRPCBridge.unknownPeerName)` で始めればよい。
@MainActor
@Observable
public final class SharedCoordinateSpaceRPCBridge {
    /// 参照中のホストが抜けたときの引き継ぎ方
    public enum HandoverPolicy {
        /// 何もしない。アプリが `onPeerLeft` などで `handOver(to:)` を呼ぶ
        case manual
        /// 残った端末（自端末を含む）のうち Peer ID が最も小さい端末がホストになる。
        /// どの端末でも同じ結果になるので、相談せずに決まる
        case smallestPeerID
        /// 残った端末（自端末を含む）の Peer ID から新しいホストを選ぶ。`nil` なら何もしない
        case custom(@MainActor (_ candidates: [Int]) -> Int?)
    }

    public struct Configuration {
        public var handoverPolicy: HandoverPolicy = .smallestPeerID
        /// 切断した端末を `space.removePeer(_:)` で取り除く
        public var removesDisconnectedPeers = true
        /// 自端末がホストのとき、新しく接続した端末に全量同期を送る
        public var sendsFullSyncToNewPeers = true
        /// 追従端末で、参照中のホストがつながっていない（未定・切断済み）ときに、ホストから届いたメッセージの送り手に `followReference(_:)` する
        public var followsAnnouncedReference = true

        public init() {}
    }

    /// `role` の初期値などで使う「まだわからない端末」の名前。どの Peer ID にも対応しないので、この名前宛てのメッセージは送られない
    public nonisolated static let unknownPeerName = ""

    public let space: SharedCoordinateSpace
    @ObservationIgnored public let transport: any MeshSyncRPCTransport
    @ObservationIgnored public var configuration: Configuration

    /// 通信できる相手の Peer ID（小さい順）
    public private(set) var connectedPeerIDs: [Int] = []

    /// 端末が接続した
    @ObservationIgnored public var onPeerJoined: (@MainActor (_ peerID: Int) -> Void)?
    /// 端末が切断した（`removePeer` と、必要ならホストの引き継ぎを済ませたあとに呼ばれる）
    @ObservationIgnored public var onPeerLeft: (@MainActor (_ peerID: Int) -> Void)?
    /// ホストの引き継ぎで、自端末が選ばれたが `promoteToReference()` に失敗した（位置合わせが済んでいない）
    @ObservationIgnored public var onHandoverFailed: (@MainActor () -> Void)?

    private let handler: MeshSyncRPCHandler

    /// ImmersiveRPCKit の `RPCModel` につなぐ。
    ///
    /// - Parameters:
    ///   - space: つなぐ `SharedCoordinateSpace`。`send` はこのブリッジが上書きする
    ///   - rpcModel: `handler.registration` を `entities` に登録した `RPCModel`
    ///   - handler: `MeshSyncEntity` のハンドラ
    public convenience init(
        space: SharedCoordinateSpace,
        rpcModel: RPCModel,
        handler: MeshSyncRPCHandler,
        configuration: Configuration = .init()
    ) {
        self.init(space: space, transport: RPCModelMeshSyncTransport(rpcModel: rpcModel), handler: handler, configuration: configuration)
    }

    /// 任意の通信路につなぐ（テストや、`RPCModel` を包んだ独自の通信路向け）
    public init(
        space: SharedCoordinateSpace,
        transport: any MeshSyncRPCTransport,
        handler: MeshSyncRPCHandler,
        configuration: Configuration = .init()
    ) {
        self.space = space
        self.transport = transport
        self.handler = handler
        self.configuration = configuration
        connectedPeerIDs = transport.connectedPeerIDs.sorted()

        space.send = { [weak self] data, destination in self?.send(data, to: destination) }
        handler.onPayload = { [weak self] payload in self?.handle(payload) }
        transport.onConnectedPeersChange = { [weak self] peers in self?.connectedPeersDidChange(peers) }
    }

    /// 送受信をやめる（`space.send` などを外す）
    public func detach() {
        space.send = nil
        handler.onPayload = nil
        transport.onConnectedPeersChange = nil
    }

    // MARK: - 端末の名前

    /// Peer ID に対応する端末の名前（`SharedCoordinateSpace` の `Role` や `remoteMaps` のキー）
    public nonisolated static func peerName(for peerID: Int) -> String {
        MeshSyncPeerName.name(for: peerID)
    }

    /// 端末の名前に対応する Peer ID。`peerName(for:)` で作った名前でなければ `nil`
    public nonisolated static func peerID(for name: String) -> Int? {
        MeshSyncPeerName.peerID(for: name)
    }

    /// 自端末の Peer ID
    public var localPeerID: Int { transport.localPeerID }

    /// 自端末の名前
    public var localPeerName: String { Self.peerName(for: localPeerID) }

    /// 現在のホストの Peer ID（自端末がホストなら自端末）。追従端末でホストが未定なら `nil`
    public var referencePeerID: Int? {
        switch space.role {
        case .reference: localPeerID
        case .follower(let name): Self.peerID(for: name)
        }
    }

    /// Peer ID が最も小さい端末（`HandoverPolicy.smallestPeerID` の選び方）
    public nonisolated static func smallestPeerID(in candidates: some Sequence<Int>) -> Int? {
        candidates.min()
    }

    // MARK: - ホストの引き継ぎ

    /// `peerID` をホストにする。自端末なら `promoteToReference()`、ほかの端末なら `followReference(_:)` する。
    ///
    /// すべての端末で同じ `peerID` を指定して呼ぶ。
    /// - Returns: 自端末を指定し、位置合わせが済んでおらず引き継げなかったときは `false`
    @discardableResult
    public func handOver(to peerID: Int) -> Bool {
        if peerID == localPeerID {
            if space.role == .reference { return true }
            return space.promoteToReference()
        }
        space.followReference(Self.peerName(for: peerID))
        return true
    }

    private func handleReferenceLeft() {
        let candidates = connectedPeerIDs + [localPeerID]
        let next: Int?
        switch configuration.handoverPolicy {
        case .manual: return
        case .smallestPeerID: next = Self.smallestPeerID(in: candidates)
        case .custom(let choose): next = choose(candidates.sorted())
        }
        guard let next else { return }
        if !handOver(to: next) { onHandoverFailed?() }
    }

    // MARK: - 送信

    private func send(_ data: Data, to destination: MeshSyncDestination) {
        var payload = MeshSyncRPCPayload(sender: localPeerID, senderIsReference: space.role == .reference, data: data)
        switch destination {
        case .broadcast:
            broadcast(payload)
        case .peer(let name):
            guard let peerID = Self.peerID(for: name) else { return }
            payload.target = peerID
            transport.send(payload, to: peerID)
        }
    }

    private func broadcast(_ payload: MeshSyncRPCPayload) {
        guard !connectedPeerIDs.isEmpty else { return }
        transport.broadcast(payload)
    }

    // MARK: - 受信

    func handle(_ payload: MeshSyncRPCPayload) {
        let local = localPeerID
        // ImmersiveRPCKit の run(syncAll:) は自端末のハンドラも呼ぶ
        guard payload.sender != local else { return }
        if let target = payload.target, target != local { return }

        let name = Self.peerName(for: payload.sender)
        if payload.senderIsReference { adoptReferenceIfNeeded(name) }
        space.receive(payload.data, from: name)
    }

    /// ホストを知らない（参照中のホストがつながっていない）追従端末なら、送り手をホストにする
    private func adoptReferenceIfNeeded(_ name: String) {
        guard configuration.followsAnnouncedReference, case .follower(let current) = space.role, current != name else { return }
        if let currentID = Self.peerID(for: current), connectedPeerIDs.contains(currentID) { return }
        space.followReference(name)
    }

    // MARK: - 接続・切断

    func connectedPeersDidChange(_ peers: [Int]) {
        let previous = Set(connectedPeerIDs)
        let current = Set(peers)
        connectedPeerIDs = current.sorted()

        let joined = current.subtracting(previous).sorted()
        if configuration.sendsFullSyncToNewPeers && space.role == .reference {
            // 1 対 1 の全量同期は通し番号を進めないので、ほかの追従端末には影響しない
            for peerID in joined { space.sendFullSync(to: .peer(Self.peerName(for: peerID))) }
        }
        for peerID in joined { onPeerJoined?(peerID) }
        for peerID in previous.subtracting(current).sorted() {
            let name = Self.peerName(for: peerID)
            let wasReference = space.role == .follower(referencePeer: name)
            if configuration.removesDisconnectedPeers { space.removePeer(name) }
            if wasReference { handleReferenceLeft() }
            onPeerLeft?(peerID)
        }
    }
}
