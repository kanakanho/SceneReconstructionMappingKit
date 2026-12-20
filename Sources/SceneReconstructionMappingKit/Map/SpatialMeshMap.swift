//
//  SpatialMeshMap.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// ある端末のワールド座標で表した空間メッシュの集合（`MeshAnchor` ごとの点群）
public struct SpatialMeshMap: Sendable {
    /// パッチを表している座標系の識別子（`MeshSyncMessage.frameID`）。変わったら座標系が変わったことを意味する
    public private(set) var frameID: UUID?
    /// 基準端末から受け取った共有座標のメッシュ
    public var isReferenceFrame = false
    public private(set) var patches: [UUID: MeshPatch] = [:]
    /// 内容が変わるたびに増える番号
    public private(set) var revision: UInt64 = 0

    public init(frameID: UUID? = nil) {
        self.frameID = frameID
    }

    public var isEmpty: Bool { patches.isEmpty }
    public var pointCount: Int { patches.values.reduce(0) { $0 + $1.localPoints.count } }

    public mutating func update(_ patch: MeshPatch) {
        patches[patch.id] = patch
        revision &+= 1
    }

    public mutating func remove(id: UUID) {
        if patches.removeValue(forKey: id) != nil { revision &+= 1 }
    }

    /// `ids` に含まれないパッチを取り除く
    public mutating func retainOnly(_ ids: Set<UUID>) {
        let before = patches.count
        patches = patches.filter { ids.contains($0.key) }
        if patches.count != before { revision &+= 1 }
    }

    /// すべて捨てて新しい座標系として始める
    public mutating func reset(frameID: UUID?) {
        self.frameID = frameID
        isReferenceFrame = false
        patches.removeAll()
        revision &+= 1
    }

    /// ワールド座標の点群
    ///
    /// - Parameters:
    ///   - voxelSize: まとめるボクセル幅 (m)。0 以下なら間引かない
    ///   - center: 指定すると `radius` 以内の点だけを使う
    public func pointCloud(voxelSize: Float = 0.04, center: SIMD3<Float>? = nil, radius: Float = .infinity) -> PointCloud {
        var points: [SurfacePoint] = []
        points.reserveCapacity(pointCount)
        for patch in patches.values {
            for p in patch.worldPoints {
                if let center, simd_distance(p.position, center) > radius { continue }
                points.append(p)
            }
        }
        return PointCloud(points: points).voxelDownsampled(voxelSize: voxelSize)
    }
}
