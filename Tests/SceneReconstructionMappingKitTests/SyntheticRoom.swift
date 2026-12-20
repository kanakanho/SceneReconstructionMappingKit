import Foundation
import simd

@testable import SceneReconstructionMappingKit

/// 再現性のある疑似乱数
struct SeededGenerator: RandomNumberGenerator {
    var state: UInt64
    init(seed: UInt64) { state = seed &+ 0x9E37_79B9_7F4A_7C15 }
    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
}

/// 法線が室内側を向いた、家具のある非対称な部屋の点群
enum SyntheticRoom {
    static func make(spacing: Float = 0.03) -> PointCloud {
        var points: [SurfacePoint] = []
        let w: Float = 6.0
        let d: Float = 4.5
        let h: Float = 2.6

        func plane(origin: SIMD3<Float>, u: SIMD3<Float>, v: SIMD3<Float>, normal: SIMD3<Float>) {
            let lu = simd_length(u)
            let lv = simd_length(v)
            let nu = Int(lu / spacing)
            let nv = Int(lv / spacing)
            for i in 0...nu {
                for j in 0...nv {
                    let p = origin + u * (Float(i) / Float(max(nu, 1))) + v * (Float(j) / Float(max(nv, 1)))
                    points.append(SurfacePoint(position: p, normal: normal))
                }
            }
        }

        /// 箱（底面なし）。法線は外向き
        func box(min lo: SIMD3<Float>, max hi: SIMD3<Float>) {
            let s = hi - lo
            plane(origin: SIMD3(lo.x, hi.y, lo.z), u: SIMD3(s.x, 0, 0), v: SIMD3(0, 0, s.z), normal: SIMD3(0, 1, 0))
            plane(origin: lo, u: SIMD3(s.x, 0, 0), v: SIMD3(0, s.y, 0), normal: SIMD3(0, 0, -1))
            plane(origin: SIMD3(lo.x, lo.y, hi.z), u: SIMD3(s.x, 0, 0), v: SIMD3(0, s.y, 0), normal: SIMD3(0, 0, 1))
            plane(origin: lo, u: SIMD3(0, 0, s.z), v: SIMD3(0, s.y, 0), normal: SIMD3(-1, 0, 0))
            plane(origin: SIMD3(hi.x, lo.y, lo.z), u: SIMD3(0, 0, s.z), v: SIMD3(0, s.y, 0), normal: SIMD3(1, 0, 0))
        }

        // 床・天井
        plane(origin: .zero, u: SIMD3(w, 0, 0), v: SIMD3(0, 0, d), normal: SIMD3(0, 1, 0))
        plane(origin: SIMD3(0, h, 0), u: SIMD3(w, 0, 0), v: SIMD3(0, 0, d), normal: SIMD3(0, -1, 0))
        // 壁（室内向き）
        plane(origin: .zero, u: SIMD3(w, 0, 0), v: SIMD3(0, h, 0), normal: SIMD3(0, 0, 1))
        plane(origin: SIMD3(0, 0, d), u: SIMD3(w, 0, 0), v: SIMD3(0, h, 0), normal: SIMD3(0, 0, -1))
        plane(origin: .zero, u: SIMD3(0, 0, d), v: SIMD3(0, h, 0), normal: SIMD3(1, 0, 0))
        plane(origin: SIMD3(w, 0, 0), u: SIMD3(0, 0, d), v: SIMD3(0, h, 0), normal: SIMD3(-1, 0, 0))
        // 家具（部屋の対称性を崩す）
        box(min: SIMD3(1.0, 0, 0.8), max: SIMD3(2.4, 0.74, 1.6))  // 机
        box(min: SIMD3(4.8, 0, 0.0), max: SIMD3(6.0, 1.8, 0.45))  // 棚
        box(min: SIMD3(3.6, 0, 3.0), max: SIMD3(4.1, 0.45, 3.5))  // 椅子
        box(min: SIMD3(0.0, 0, 3.6), max: SIMD3(0.6, 2.0, 4.5))  // ロッカー
        return PointCloud(points: points)
    }

    /// 位置と法線にノイズを加える
    static func addNoise(_ cloud: PointCloud, sigma: Float, seed: UInt64) -> PointCloud {
        var rng = SeededGenerator(seed: seed)
        func gaussian() -> Float {
            let u1 = Float.random(in: Float.ulpOfOne..<1, using: &rng)
            let u2 = Float.random(in: 0..<1, using: &rng)
            return (-2 * log(u1)).squareRoot() * cos(2 * .pi * u2)
        }
        return PointCloud(
            points: cloud.points.map { p in
                let n = simd_normalize(p.normal + SIMD3(gaussian(), gaussian(), gaussian()) * 0.05)
                return SurfacePoint(position: p.position + SIMD3(gaussian(), gaussian(), gaussian()) * sigma, normal: n)
            })
    }

    /// 正解の「基準 ← 自端末」変換
    static let truth = simd_float4x4(yaw: 37 * .pi / 180, translation: SIMD3(1.3, -0.4, -2.1))
}

func assertClose(
    _ estimate: simd_float4x4, _ truth: simd_float4x4, cloud: PointCloud, tolerance: Float
) -> (displacement: Float, angle: Float) {
    let displacement = PoseDifference.maximumDisplacement(from: estimate, to: truth, at: cloud.probePoints)
    let angle = rotationAngle(from: estimate.rotation, to: truth.rotation)
    return (displacement, angle)
}
