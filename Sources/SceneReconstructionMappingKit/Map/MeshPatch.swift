//
//  MeshPatch.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// 1 つの `MeshAnchor` を間引いた点群。端末間で送る単位
public struct MeshPatch: Sendable, Identifiable, Equatable {
    /// `MeshAnchor.id`
    public var id: UUID
    /// アンカー座標 → ワールド座標
    public var originFromAnchor: simd_float4x4
    /// アンカー座標の点（法線つき）
    public var localPoints: [SurfacePoint]

    public init(id: UUID, originFromAnchor: simd_float4x4, localPoints: [SurfacePoint]) {
        self.id = id
        self.originFromAnchor = originFromAnchor
        self.localPoints = localPoints
    }

    /// ワールド座標の点
    public var worldPoints: [SurfacePoint] {
        let r = originFromAnchor.rotationMatrix
        let t = originFromAnchor.translation
        return localPoints.map { SurfacePoint(position: r * $0.position + t, normal: r * $0.normal) }
    }

    /// 送信サイズの目安（バイト、圧縮前）
    var estimatedByteCount: Int { 96 + localPoints.count * Self.bytesPerPoint }

    static let bytesPerPoint = 15
}

// MARK: - Codable（点は詰めたバイナリで送る）

extension MeshPatch: Codable {
    private enum CodingKeys: String, CodingKey {
        case id, transform, points
    }

    public init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        id = try c.decode(UUID.self, forKey: .id)
        guard let m = simd_float4x4(columnMajorArray: try c.decode([Float].self, forKey: .transform)) else {
            throw DecodingError.dataCorruptedError(forKey: .transform, in: c, debugDescription: "transform must have 16 elements")
        }
        originFromAnchor = m
        localPoints = try Self.unpack(c.decode(Data.self, forKey: .points))
    }

    public func encode(to encoder: Encoder) throws {
        var c = encoder.container(keyedBy: CodingKeys.self)
        try c.encode(id, forKey: .id)
        try c.encode(originFromAnchor.columnMajorArray, forKey: .transform)
        try c.encode(Self.pack(localPoints), forKey: .points)
    }

    /// 1 点 15 バイト: 位置 Float32 × 3 + 法線 Int8 × 3（リトルエンディアン）
    static func pack(_ points: [SurfacePoint]) -> Data {
        var data = Data(capacity: points.count * bytesPerPoint)
        for p in points {
            for v in [p.position.x, p.position.y, p.position.z] {
                withUnsafeBytes(of: v.bitPattern.littleEndian) { data.append(contentsOf: $0) }
            }
            for v in [p.normal.x, p.normal.y, p.normal.z] {
                data.append(UInt8(bitPattern: Int8(max(-127, min(127, (v * 127).rounded())))))
            }
        }
        return data
    }

    static func unpack(_ data: Data) throws -> [SurfacePoint] {
        guard data.count % bytesPerPoint == 0 else {
            throw DecodingError.dataCorrupted(.init(codingPath: [], debugDescription: "packed point data is truncated"))
        }
        let bytes = [UInt8](data)
        var points: [SurfacePoint] = []
        points.reserveCapacity(bytes.count / bytesPerPoint)
        var i = 0
        func float() -> Float {
            let bits = UInt32(bytes[i]) | UInt32(bytes[i + 1]) << 8 | UInt32(bytes[i + 2]) << 16 | UInt32(bytes[i + 3]) << 24
            i += 4
            return Float(bitPattern: bits)
        }
        func component() -> Float {
            defer { i += 1 }
            return Float(Int8(bitPattern: bytes[i])) / 127
        }
        while i < bytes.count {
            let position = SIMD3<Float>(float(), float(), float())
            let normal = SIMD3<Float>(component(), component(), component())
            let length = simd_length(normal)
            points.append(SurfacePoint(position: position, normal: length > 0 ? normal / length : SIMD3<Float>(0, 1, 0)))
        }
        return points
    }
}
