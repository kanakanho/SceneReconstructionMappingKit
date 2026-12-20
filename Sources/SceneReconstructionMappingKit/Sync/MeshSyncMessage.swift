//
//  MeshSyncMessage.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// 空間メッシュを端末間で同期するメッセージ。
///
/// 通信路は問わない（MultipeerConnectivity、ImmersiveRPCKit、GroupActivities など）。
/// `encoded()` したバイト列を送り、受け手は `MeshSyncMessage(data:)` で復元する。
public struct MeshSyncMessage: Sendable, Codable {
    public enum Payload: Sendable, Codable {
        /// 追加・更新されたパッチ
        case patches([MeshPatch])
        /// 削除されたパッチ
        case removals([UUID])
        /// 送り手が現在持っているパッチの一覧。受け手はこれに含まれないパッチを捨てる（全量同期の先頭で送る）
        case inventory([UUID])
        /// 全量同期の要求
        case fullSyncRequest
    }

    /// パッチを表している座標系の識別子。
    ///
    /// 基準端末は共有座標の識別子、それ以外は自分の ARKit セッション（ワールド座標）の識別子を使う。
    /// ホストを引き継いだ端末は、引き継いだ共有座標の識別子で、共有座標に直したパッチを送る
    public var frameID: UUID
    /// 送り手が基準端末で、`frameID` が共有座標を指す
    public var isReferenceFrame: Bool
    /// 送り手・座標系ごとの通し番号（全員に送ったメッセージだけで数える）
    public var sequence: UInt64
    /// 特定の端末だけに送ったメッセージ（全量同期の返信など）。
    ///
    /// 通し番号を進めず、`sequence` には送った時点の最新の通し番号が入る。
    /// 受け手は取りこぼしの判定に使わず、次に全員宛てで届く番号の起点にする。
    /// こうしないと、1 対 1 のメッセージを受け取らなかったほかの端末には番号が飛んで見える
    public var isUnicast: Bool
    public var payload: Payload

    public init(frameID: UUID, isReferenceFrame: Bool, sequence: UInt64, isUnicast: Bool = false, payload: Payload) {
        self.frameID = frameID
        self.isReferenceFrame = isReferenceFrame
        self.sequence = sequence
        self.isUnicast = isUnicast
        self.payload = payload
    }

    private enum CodingKeys: String, CodingKey {
        case frameID, isReferenceFrame, sequence, isUnicast, payload
    }

    public init(from decoder: any Decoder) throws {
        let container = try decoder.container(keyedBy: CodingKeys.self)
        frameID = try container.decode(UUID.self, forKey: .frameID)
        isReferenceFrame = try container.decode(Bool.self, forKey: .isReferenceFrame)
        sequence = try container.decode(UInt64.self, forKey: .sequence)
        isUnicast = try container.decodeIfPresent(Bool.self, forKey: .isUnicast) ?? false
        payload = try container.decode(Payload.self, forKey: .payload)
    }

    /// バイナリ plist + LZFSE 圧縮
    public func encoded() throws -> Data {
        let encoder = PropertyListEncoder()
        encoder.outputFormat = .binary
        let raw = try encoder.encode(self)
        return try (raw as NSData).compressed(using: .lzfse) as Data
    }

    public init(data: Data) throws {
        let raw = try (data as NSData).decompressed(using: .lzfse) as Data
        self = try PropertyListDecoder().decode(MeshSyncMessage.self, from: raw)
    }
}

/// メッセージの宛先
public enum MeshSyncDestination: Sendable, Hashable {
    /// 全員
    case broadcast
    /// 特定の端末（全量同期の返信など）
    case peer(String)
}

/// 自端末のメッシュの変化を溜めて、一定間隔でまとめて送るメッセージを作る
struct MeshSyncPublisher {
    /// 送るパッチを表す座標系
    private(set) var frameID = UUID()
    private(set) var isReferenceFrame = false
    /// 自端末のワールド座標 → 送る座標系
    private(set) var frameFromLocal = matrix_identity_float4x4
    private var sequence: UInt64 = 0
    private var dirty: Set<UUID> = []
    private var removed: Set<UUID> = []
    /// 1 メッセージの大きさの目安（圧縮前、バイト）
    var maximumMessageBytes = 256 * 1024

    var hasPendingChanges: Bool { !dirty.isEmpty || !removed.isEmpty }

    /// 送る座標系を切り替える。受け手は座標系が変わったら持っているパッチを捨てるので、溜まっている変化も捨てる
    mutating func setFrame(_ id: UUID, isReference: Bool, frameFromLocal: simd_float4x4) {
        guard id != frameID || isReference != isReferenceFrame || frameFromLocal != self.frameFromLocal else { return }
        frameID = id
        isReferenceFrame = isReference
        self.frameFromLocal = frameFromLocal
        sequence = 0
        dirty.removeAll()
        removed.removeAll()
    }

    mutating func markUpdated(_ id: UUID) {
        dirty.insert(id)
        removed.remove(id)
    }

    mutating func markRemoved(_ id: UUID) {
        dirty.remove(id)
        removed.insert(id)
    }

    /// 溜まっている変化をメッセージにする
    mutating func flush(map: SpatialMeshMap) -> [MeshSyncMessage] {
        var messages: [MeshSyncMessage] = []
        if !removed.isEmpty {
            messages.append(next(.removals(Array(removed))))
            removed.removeAll()
        }
        let patches = dirty.compactMap { map.patches[$0] }
        dirty.removeAll()
        messages += chunked(patches)
        return messages
    }

    /// 全量同期のメッセージ（一覧 + すべてのパッチ）。
    ///
    /// 全員宛てなら溜まっている変化も含むので、それを捨てる。
    /// 1 対 1 なら通し番号を進めず、溜まっている変化もほかの端末に送るために残す
    mutating func fullSync(map: SpatialMeshMap, unicast: Bool = false) -> [MeshSyncMessage] {
        if !unicast {
            dirty.removeAll()
            removed.removeAll()
        }
        return [next(.inventory(Array(map.patches.keys)), unicast: unicast)] + chunked(Array(map.patches.values), unicast: unicast)
    }

    /// 全量同期の要求（相手 1 台宛てなので通し番号を進めない）
    mutating func fullSyncRequest() -> MeshSyncMessage {
        next(.fullSyncRequest, unicast: true)
    }

    private mutating func chunked(_ patches: [MeshPatch], unicast: Bool = false) -> [MeshSyncMessage] {
        var messages: [MeshSyncMessage] = []
        var batch: [MeshPatch] = []
        var bytes = 0
        for var patch in patches {
            if frameFromLocal != matrix_identity_float4x4 {
                patch.originFromAnchor = frameFromLocal * patch.originFromAnchor
            }
            if !batch.isEmpty && bytes + patch.estimatedByteCount > maximumMessageBytes {
                messages.append(next(.patches(batch), unicast: unicast))
                batch.removeAll()
                bytes = 0
            }
            batch.append(patch)
            bytes += patch.estimatedByteCount
        }
        if !batch.isEmpty { messages.append(next(.patches(batch), unicast: unicast)) }
        return messages
    }

    private mutating func next(_ payload: MeshSyncMessage.Payload, unicast: Bool = false) -> MeshSyncMessage {
        if !unicast { sequence += 1 }
        return MeshSyncMessage(frameID: frameID, isReferenceFrame: isReferenceFrame, sequence: sequence, isUnicast: unicast, payload: payload)
    }
}
