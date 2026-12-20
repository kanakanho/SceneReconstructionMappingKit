//
//  MeshExchange.swift
//  SceneReconstructionMappingKit
//

import Foundation
import Observation
import simd

/// 自端末のメッシュを配り、ほかの端末のメッシュを受け取って保持する（`SharedCoordinateSpace` と `PeerCoordinateSolver` の共通部分）。
///
/// - エンコード・デコードはメインスレッドの外で行い、送る順序・処理する順序は保つ
/// - 全員宛てのメッセージの通し番号で取りこぼしを検出し、全量同期を頼み直す
/// - 座標系の扱い（どの座標系で配るか、相手の座標系が変わったらどうするか）は持ち主が決める
@MainActor
@Observable
final class MeshExchange {
    private(set) var localMap = SpatialMeshMap()
    private(set) var remoteMaps: [String: SpatialMeshMap] = [:]
    /// 送信・受信の処理待ちのメッセージがある
    private(set) var hasPendingMessages = false

    @ObservationIgnored var send: (@MainActor (Data, MeshSyncDestination) -> Void)?
    @ObservationIgnored var onReceiveError: (@MainActor (any Error, String) -> Void)?
    /// 相手から全量同期を頼まれた
    @ObservationIgnored var onFullSyncRequest: (@MainActor (_ peer: String) -> Void)?
    /// 相手が配る座標系が変わった（`hadMesh`: 前の座標系のメッシュを持っていた）。保持していたメッシュはすでに捨ててある
    @ObservationIgnored var onRemoteFrameChanged: (@MainActor (_ peer: String, _ message: MeshSyncMessage, _ hadMesh: Bool) -> Void)?
    /// 取りこぼしで全量同期を頼み直す最短の間隔
    @ObservationIgnored var fullSyncRequestInterval: Duration = .seconds(5)

    @ObservationIgnored private var publisher = MeshSyncPublisher()
    @ObservationIgnored private var lastSequences: [String: (frame: UUID, sequence: UInt64)] = [:]
    @ObservationIgnored private var lastFullSyncRequest: [String: ContinuousClock.Instant] = [:]
    /// 送信の列。エンコードは並列に進むが、送る順序は保つ
    @ObservationIgnored private var outgoingTail: Task<Void, Never>?
    /// 受信の列。デコードは並列に進むが、処理する順序は保つ
    @ObservationIgnored private var incomingTail: Task<Void, Never>?
    @ObservationIgnored private var pendingMessageCount = 0 {
        didSet { if (pendingMessageCount > 0) != hasPendingMessages { hasPendingMessages = pendingMessageCount > 0 } }
    }

    init(localFrameID: UUID) {
        localMap.reset(frameID: localFrameID)
    }

    // MARK: - 自端末のメッシュ

    /// 自端末のワールド座標が変わった。メッシュを捨てる
    func resetLocalMap(frameID: UUID) {
        localMap.reset(frameID: frameID)
    }

    /// 配る座標系（`frameFromLocal` で自端末のメッシュを直して送る）
    func setPublishedFrame(_ id: UUID, isReference: Bool, frameFromLocal: simd_float4x4) {
        publisher.setFrame(id, isReference: isReference, frameFromLocal: frameFromLocal)
    }

    var hasPendingChanges: Bool { publisher.hasPendingChanges }

    func updateLocalMesh(_ patch: MeshPatch) {
        localMap.update(patch)
        publisher.markUpdated(patch.id)
    }

    func removeLocalMesh(id: UUID) {
        localMap.remove(id: id)
        publisher.markRemoved(id)
    }

    // MARK: - 送信

    /// 溜まっている変化を全員に送る
    func flush() {
        guard publisher.hasPendingChanges else { return }
        deliver(publisher.flush(map: localMap), to: .broadcast)
    }

    /// 自端末のメッシュをすべて送る
    func sendFullSync(to destination: MeshSyncDestination) {
        deliver(publisher.fullSync(map: localMap, unicast: destination != .broadcast), to: destination)
    }

    func requestFullSync(from peer: String) {
        lastFullSyncRequest[peer] = .now
        deliver([publisher.fullSyncRequest()], to: .peer(peer))
    }

    /// 全量同期を頼む（同じ相手には `fullSyncRequestInterval` に 1 回まで）
    func requestFullSyncIfNeeded(from peer: String) {
        if let last = lastFullSyncRequest[peer], ContinuousClock.now - last < fullSyncRequestInterval { return }
        requestFullSync(from: peer)
    }

    func waitForPendingMessages() async {
        while pendingMessageCount > 0 {
            await outgoingTail?.value
            await incomingTail?.value
        }
    }

    /// エンコードをメインスレッドの外で行い、順序を保ってメインスレッドで送る
    private func deliver(_ messages: [MeshSyncMessage], to destination: MeshSyncDestination) {
        guard !messages.isEmpty, send != nil else { return }
        pendingMessageCount += 1
        let previous = outgoingTail
        outgoingTail = Task.detached(priority: .utility) { [weak self] in
            var encoded: [Data] = []
            var failure: (any Error)?
            for message in messages {
                do { encoded.append(try message.encoded()) } catch { failure = error }
            }
            await previous?.value
            await self?.dispatch(encoded, to: destination, failure: failure)
        }
    }

    private func dispatch(_ encoded: [Data], to destination: MeshSyncDestination, failure: (any Error)?) {
        pendingMessageCount -= 1
        if let failure { assertionFailure("MeshSyncMessage encoding failed: \(failure)") }
        guard let send else { return }
        for data in encoded { send(data, destination) }
    }

    // MARK: - 受信

    /// デコードはメインスレッドの外で行い、届いた順に反映する
    func receive(_ data: Data, from peer: String) {
        pendingMessageCount += 1
        let previous = incomingTail
        incomingTail = Task.detached(priority: .utility) { [weak self] in
            let decoded = Result { try MeshSyncMessage(data: data) }
            await previous?.value
            await self?.handleDecoded(decoded, from: peer)
        }
    }

    private func handleDecoded(_ decoded: Result<MeshSyncMessage, any Error>, from peer: String) {
        pendingMessageCount -= 1
        switch decoded {
        case .success(let message): receive(message, from: peer)
        case .failure(let error): onReceiveError?(error, peer)
        }
    }

    func receive(_ message: MeshSyncMessage, from peer: String) {
        if case .fullSyncRequest = message.payload {
            onFullSyncRequest?(peer)
            return
        }

        let lastSequence = lastSequences[peer].flatMap { $0.frame == message.frameID ? $0.sequence : nil }
        if let lastSequence {
            // 古いメッセージ・重複は捨てる（中身は、すでに受け取った全量同期などに含まれている）。
            // 1 対 1 のメッセージは通し番号を進めないので、同じ番号までは受け取る
            if message.isUnicast ? message.sequence < lastSequence : message.sequence <= lastSequence { return }
        }

        // 取り出してから書き換えると、辞書の中身を丸ごと複製せずに済む
        var map = remoteMaps.removeValue(forKey: peer) ?? SpatialMeshMap()
        var needsFullSync = false
        var frameChange: Bool?
        if map.frameID != message.frameID {
            frameChange = !map.isEmpty
            map.reset(frameID: message.frameID)
            if case .inventory = message.payload {} else { needsFullSync = true }
        } else if !message.isUnicast, let lastSequence, message.sequence != lastSequence + 1 {
            // 取りこぼし（1 対 1 のメッセージは番号の起点を知らせるだけなので判定しない）
            needsFullSync = true
        }
        map.isReferenceFrame = message.isReferenceFrame
        lastSequences[peer] = (message.frameID, message.sequence)

        switch message.payload {
        case .patches(let patches):
            for patch in patches { map.update(patch) }
        case .removals(let ids):
            for id in ids { map.remove(id: id) }
        case .inventory(let ids):
            map.retainOnly(Set(ids))
        case .fullSyncRequest:
            break
        }
        remoteMaps[peer] = map

        if let hadMesh = frameChange { onRemoteFrameChanged?(peer, message, hadMesh) }
        if needsFullSync { requestFullSyncIfNeeded(from: peer) }
    }

    func removePeer(_ peer: String) {
        remoteMaps.removeValue(forKey: peer)
        lastSequences.removeValue(forKey: peer)
        lastFullSyncRequest.removeValue(forKey: peer)
    }
}
