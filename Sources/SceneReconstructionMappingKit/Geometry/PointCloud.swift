//
//  PointCloud.swift
//  SceneReconstructionMappingKit
//

import simd

/// 法線つきの表面点
public struct SurfacePoint: Sendable, Hashable {
    public var position: SIMD3<Float>
    /// 単位法線。再構成メッシュの法線は空間（観測者）側を向く
    public var normal: SIMD3<Float>

    public init(position: SIMD3<Float>, normal: SIMD3<Float>) {
        self.position = position
        self.normal = normal
    }
}

/// 法線つきの点群
public struct PointCloud: Sendable {
    public var points: [SurfacePoint]

    public init(points: [SurfacePoint] = []) {
        self.points = points
    }

    public var count: Int { points.count }
    public var isEmpty: Bool { points.isEmpty }

    /// 重心
    public var centroid: SIMD3<Float> {
        guard !points.isEmpty else { return .zero }
        return points.reduce(SIMD3<Float>.zero) { $0 + $1.position } / Float(points.count)
    }

    /// 軸平行な境界箱
    public var bounds: (min: SIMD3<Float>, max: SIMD3<Float>)? {
        guard let first = points.first else { return nil }
        var lo = first.position
        var hi = first.position
        for p in points {
            lo = simd_min(lo, p.position)
            hi = simd_max(hi, p.position)
        }
        return (lo, hi)
    }

    /// 境界箱の 8 隅と中心。姿勢の差を「コンテンツがどれだけ動くか」で測るのに使う
    var probePoints: [SIMD3<Float>] {
        guard let (lo, hi) = bounds else { return [.zero] }
        var result: [SIMD3<Float>] = [(lo + hi) / 2]
        for i in 0..<8 {
            result.append(
                SIMD3<Float>(
                    i & 1 == 0 ? lo.x : hi.x,
                    i & 2 == 0 ? lo.y : hi.y,
                    i & 4 == 0 ? lo.z : hi.z
                ))
        }
        return result
    }

    /// 変換した点群
    public func transformed(by m: simd_float4x4) -> PointCloud {
        let r = m.rotationMatrix
        let t = m.translation
        return PointCloud(points: points.map { SurfacePoint(position: r * $0.position + t, normal: r * $0.normal) })
    }

    /// ボクセルごとに平均した点群。法線が打ち消し合うボクセル（薄い物体の表裏など）は捨てる
    public func voxelDownsampled(voxelSize: Float) -> PointCloud {
        guard voxelSize > 0, !points.isEmpty else { return self }
        let inv = 1 / voxelSize
        var index: [Int64: Int] = [:]
        index.reserveCapacity(points.count / 2)
        var sums: [(position: SIMD3<Float>, normal: SIMD3<Float>, count: Float)] = []
        for p in points {
            let key = VoxelKey.make(p.position * inv)
            if let i = index[key] {
                sums[i].position += p.position
                sums[i].normal += p.normal
                sums[i].count += 1
            } else {
                index[key] = sums.count
                sums.append((p.position, p.normal, 1))
            }
        }
        var result: [SurfacePoint] = []
        result.reserveCapacity(sums.count)
        for s in sums {
            let len = simd_length(s.normal)
            guard len > 0.5 * s.count else { continue }
            result.append(SurfacePoint(position: s.position / s.count, normal: s.normal / len))
        }
        return PointCloud(points: result)
    }

    /// 最大 `maximumCount` 点になるよう等間隔に間引いた点群（決定的）
    public func subsampled(maximumCount: Int) -> PointCloud {
        guard maximumCount > 0, points.count > maximumCount else { return self }
        let step = Double(points.count) / Double(maximumCount)
        return PointCloud(points: (0..<maximumCount).map { points[Int(Double($0) * step)] })
    }
}

// MARK: - Voxel key

enum VoxelKey {
    private static let bias: Int64 = 1 << 20
    private static let mask: Int64 = (1 << 21) - 1

    /// 格子座標を 1 つの整数に詰める（各軸 ±100 万セルまで）
    @inline(__always)
    static func make(_ scaled: SIMD3<Float>) -> Int64 {
        make(Int64(scaled.x.rounded(.down)), Int64(scaled.y.rounded(.down)), Int64(scaled.z.rounded(.down)))
    }

    @inline(__always)
    static func make(_ x: Int64, _ y: Int64, _ z: Int64) -> Int64 {
        ((x + bias) & mask) << 42 | ((y + bias) & mask) << 21 | ((z + bias) & mask)
    }
}

// MARK: - 近傍探索

/// 一様格子による固定半径の最近傍探索。セル幅以下の半径で探索する
struct SpatialHashGrid {
    let cellSize: Float
    private let inverseCellSize: Float
    private var cells: [Int64: [Int32]] = [:]
    private let positions: [SIMD3<Float>]

    init(points: [SurfacePoint], cellSize: Float) {
        self.cellSize = cellSize
        inverseCellSize = 1 / cellSize
        positions = points.map(\.position)
        cells.reserveCapacity(points.count / 4)
        for (i, p) in positions.enumerated() {
            cells[VoxelKey.make(p * inverseCellSize), default: []].append(Int32(i))
        }
    }

    /// `p` から距離 `maximumDistance`（≤ セル幅）以内で最も近い点の添字
    func nearest(to p: SIMD3<Float>, maximumDistance: Float) -> Int? {
        let s = p * inverseCellSize
        let cx = Int64(s.x.rounded(.down))
        let cy = Int64(s.y.rounded(.down))
        let cz = Int64(s.z.rounded(.down))
        var best = -1
        var bestDistance = maximumDistance * maximumDistance
        for dx in -1...1 {
            for dy in -1...1 {
                for dz in -1...1 {
                    guard let bucket = cells[VoxelKey.make(cx + Int64(dx), cy + Int64(dy), cz + Int64(dz))] else { continue }
                    for i in bucket {
                        let d = simd_distance_squared(positions[Int(i)], p)
                        if d < bestDistance {
                            bestDistance = d
                            best = Int(i)
                        }
                    }
                }
            }
        }
        return best >= 0 ? best : nil
    }
}

/// 位置合わせの対象（変換先）点群。探索格子をセル幅ごとに使い回す
final class RegistrationTarget {
    let cloud: PointCloud
    private var grids: [Float: SpatialHashGrid] = [:]

    init(_ cloud: PointCloud) {
        self.cloud = cloud
    }

    func grid(cellSize: Float) -> SpatialHashGrid {
        if let g = grids[cellSize] { return g }
        let g = SpatialHashGrid(points: cloud.points, cellSize: cellSize)
        grids[cellSize] = g
        return g
    }
}
