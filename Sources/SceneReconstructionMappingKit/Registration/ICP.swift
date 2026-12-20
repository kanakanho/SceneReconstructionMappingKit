//
//  ICP.swift
//  SceneReconstructionMappingKit
//

import simd

/// 推定する自由度
public enum AlignmentDegreesOfFreedom: String, Sendable, Codable {
    /// 重力軸まわりの回転と並進の 4 自由度。
    /// visionOS のワールド座標は Y 軸が重力と逆向きにそろっているため、通常はこちらで十分かつ頑健
    case gravityAligned
    /// 回転 3 + 並進 3 の 6 自由度
    case full
}

/// 位置合わせの品質
public struct AlignmentQuality: Sendable, Equatable, Codable {
    /// 変換元の点のうち、変換先に対応点（距離・法線が一致）を持つ割合 (0...1)
    public var fitness: Float
    /// 対応点の点-平面距離の二乗平均平方根 (m)
    public var rmse: Float
    /// 対応点の数
    public var inlierCount: Int
    /// 評価に使った変換元の点の数
    public var sourceCount: Int
    /// 拘束の弱い方向（床しか見えていない等）があり、その成分は更新できなかった
    public var isDegenerate: Bool

    public init(fitness: Float, rmse: Float, inlierCount: Int, sourceCount: Int, isDegenerate: Bool) {
        self.fitness = fitness
        self.rmse = rmse
        self.inlierCount = inlierCount
        self.sourceCount = sourceCount
        self.isDegenerate = isDegenerate
    }
}

/// 点-平面 ICP の設定
public struct ICPConfiguration: Sendable {
    public var degreesOfFreedom: AlignmentDegreesOfFreedom = .gravityAligned
    /// 段階ごとの対応点の最大距離 (m)。粗い段階から順に細かくする
    public var correspondenceDistances: [Float] = [0.30, 0.12, 0.05]
    public var iterationsPerStage = 15
    /// 対応とみなす法線の内積の下限
    public var normalAgreement: Float = 0.6
    /// 変換元の点の上限（超えた分は等間隔に間引く）
    public var maximumSourcePoints = 4000
    /// 品質評価に使う対応点の最大距離 (m)
    public var evaluationDistance: Float = 0.05
    /// 正規方程式の固有値がこの比率（対最大固有値）未満の方向は更新しない
    public var degeneracyThreshold: Double = 2e-3
    /// これ未満の対応点しか得られない反復は打ち切る
    public var minimumCorrespondences = 30

    public init() {}
}

struct ICPResult {
    var transform: simd_float4x4
    var quality: AlignmentQuality
}

enum ICP {
    /// 変換元 `source` を `target` に重ねる変換を `initial` から反復的に求める
    static func align(
        source: PointCloud,
        target: RegistrationTarget,
        initial: simd_float4x4,
        configuration c: ICPConfiguration
    ) -> ICPResult {
        let src = source.subsampled(maximumCount: c.maximumSourcePoints).points
        let targetPoints = target.cloud.points
        let dof = c.degreesOfFreedom == .gravityAligned ? 4 : 6
        var transform = c.degreesOfFreedom == .gravityAligned ? initial.gravityAligned : initial.orthonormalized
        var degenerate = false

        for distance in c.correspondenceDistances {
            let grid = target.grid(cellSize: max(distance, 0.02))
            let huber = Double(max(0.01, distance / 4))
            for _ in 0..<c.iterationsPerStage {
                // swift-format-ignore: AlwaysUseLowerCamelCase
                var H = [Double](repeating: 0, count: dof * dof)
                var g = [Double](repeating: 0, count: dof)
                var count = 0
                let r = transform.rotationMatrix
                let t = transform.translation
                // swift-format-ignore: AlwaysUseLowerCamelCase
                var J = [Double](repeating: 0, count: dof)

                for p in src {
                    let pw = r * p.position + t
                    guard let j = grid.nearest(to: pw, maximumDistance: distance) else { continue }
                    let q = targetPoints[j]
                    let nw = r * p.normal
                    guard simd_dot(nw, q.normal) >= c.normalAgreement else { continue }
                    let nq = SIMD3<Double>(q.normal)
                    let pd = SIMD3<Double>(pw)
                    let residual = simd_dot(nq, pd - SIMD3<Double>(q.position))
                    let w = abs(residual) <= huber ? 1.0 : huber / abs(residual)
                    let cr = simd_cross(pd, nq)
                    if dof == 4 {
                        J[0] = cr.y
                        J[1] = nq.x
                        J[2] = nq.y
                        J[3] = nq.z
                    } else {
                        J[0] = cr.x
                        J[1] = cr.y
                        J[2] = cr.z
                        J[3] = nq.x
                        J[4] = nq.y
                        J[5] = nq.z
                    }
                    for a in 0..<dof {
                        g[a] -= w * J[a] * residual
                        for b in a..<dof { H[a * dof + b] += w * J[a] * J[b] }
                    }
                    count += 1
                }
                guard count >= c.minimumCorrespondences else { break }
                for a in 0..<dof { for b in 0..<a { H[a * dof + b] = H[b * dof + a] } }

                let solver = SymmetricSolver(matrix: H, n: dof)
                let (x, dropped) = solver.solve(g, relativeThreshold: c.degeneracyThreshold)
                degenerate = dropped > 0

                let omega: SIMD3<Double>
                let v: SIMD3<Double>
                if dof == 4 {
                    omega = SIMD3<Double>(0, x[0], 0)
                    v = SIMD3<Double>(x[1], x[2], x[3])
                } else {
                    omega = SIMD3<Double>(x[0], x[1], x[2])
                    v = SIMD3<Double>(x[3], x[4], x[5])
                }
                let angle = simd_length(omega)
                let dq =
                    angle > 1e-12
                    ? simd_quatf(angle: Float(angle), axis: SIMD3<Float>(omega / angle))
                    : simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)
                let delta = simd_float4x4(rotation: dq, translation: SIMD3<Float>(v))
                transform = (delta * transform).orthonormalized
                if c.degreesOfFreedom == .gravityAligned { transform = transform.gravityAligned }

                if angle < 1e-5 && simd_length(v) < 1e-4 { break }
            }
        }

        var quality = evaluate(
            source: src, target: target, transform: transform,
            distance: c.evaluationDistance, normalAgreement: c.normalAgreement)
        quality.isDegenerate = degenerate
        return ICPResult(transform: transform, quality: quality)
    }

    /// 各点が `transform` で対応点を持つか
    static func inlierMask(
        source: [SurfacePoint], target: RegistrationTarget, transform: simd_float4x4,
        distance: Float, normalAgreement: Float
    ) -> [Bool] {
        let grid = target.grid(cellSize: max(distance, 0.02))
        let targetPoints = target.cloud.points
        let r = transform.rotationMatrix
        let t = transform.translation
        return source.map { p in
            guard let j = grid.nearest(to: r * p.position + t, maximumDistance: distance) else { return false }
            return simd_dot(r * p.normal, targetPoints[j].normal) >= normalAgreement
        }
    }

    struct Consistency {
        /// 対応点を持つ点の数
        var inliers: Int
        /// 相手のメッシュの近く（`nearDistance` 以内）に写るのに対応点を持たない点の数
        var conflicts: Int

        func score(conflictPenalty: Float) -> Float {
            Float(inliers) - conflictPenalty * Float(conflicts)
        }
    }

    /// 重なり（一致）と食い違い（矛盾）を数える。
    /// 相手が観測していない場所に写る点は、どちらにも数えない（部分的な重なりを不利にしない）
    static func consistency(
        source: [SurfacePoint], target: RegistrationTarget, transform: simd_float4x4,
        inlierDistance: Float, nearDistance: Float = 0.2, normalAgreement: Float
    ) -> Consistency {
        let inliers = inlierMask(
            source: source, target: target, transform: transform,
            distance: inlierDistance, normalAgreement: normalAgreement)
        let nearGrid = target.grid(cellSize: nearDistance)
        var conflicts = 0
        for (p, isInlier) in zip(source, inliers) where !isInlier {
            if nearGrid.nearest(to: transform.transformPoint(p.position), maximumDistance: nearDistance) != nil {
                conflicts += 1
            }
        }
        return Consistency(inliers: inliers.filter { $0 }.count, conflicts: conflicts)
    }

    /// `transform` で重ねたときの品質
    static func evaluate(
        source: [SurfacePoint],
        target: RegistrationTarget,
        transform: simd_float4x4,
        distance: Float,
        normalAgreement: Float
    ) -> AlignmentQuality {
        let grid = target.grid(cellSize: max(distance, 0.02))
        let targetPoints = target.cloud.points
        let r = transform.rotationMatrix
        let t = transform.translation
        var inliers = 0
        var sumSquared: Float = 0
        for p in source {
            let pw = r * p.position + t
            guard let j = grid.nearest(to: pw, maximumDistance: distance) else { continue }
            let q = targetPoints[j]
            guard simd_dot(r * p.normal, q.normal) >= normalAgreement else { continue }
            let d = simd_dot(q.normal, pw - q.position)
            sumSquared += d * d
            inliers += 1
        }
        return AlignmentQuality(
            fitness: source.isEmpty ? 0 : Float(inliers) / Float(source.count),
            rmse: inliers == 0 ? .infinity : (sumSquared / Float(inliers)).squareRoot(),
            inlierCount: inliers,
            sourceCount: source.count,
            isDegenerate: false
        )
    }
}
