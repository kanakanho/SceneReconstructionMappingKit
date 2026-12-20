//
//  SceneRegistration.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// 位置合わせ全体の設定
public struct RegistrationConfiguration: Sendable {
    public var icp = ICPConfiguration()
    public var global = GlobalAlignmentConfiguration()
    /// 自端末（変換元）の点群をまとめるボクセル幅 (m)
    public var sourceVoxelSize: Float = 0.05
    /// 基準端末（変換先）の点群をまとめるボクセル幅 (m)
    public var targetVoxelSize: Float = 0.04
    /// `AlignmentResult.confidence` がこれ未満なら「曖昧」とみなす
    public var minimumConfidence: Float = 0.4

    public init() {}
}

/// 位置合わせの結果
public struct AlignmentResult: Sendable, Equatable {
    public enum Method: String, Sendable, Codable {
        /// 初期値なしの大域探索
        case global
        /// 既存の推定値（または与えた初期値）からの ICP
        case refinement
    }

    /// 自端末のワールド座標を基準端末のワールド座標へ写す行列（`p_reference = M * p_local`）
    public var referenceFromLocal: simd_float4x4
    public var quality: AlignmentQuality
    public var method: Method
    /// 大域探索で、別の姿勢に収束した次点の候補と比べた確からしさ (0...1)。
    ///
    /// `1 − 次点のスコア / 最良のスコア`（スコア = 床・天井を除いた点の「一致 − 矛盾 × 罰則」）。
    /// 対称な部屋などで次点も同じくらいもっともらしいと 0 に近づく。次点がない場合や ICP のみの場合は 1
    public var confidence: Float
    /// 曖昧（対称な部屋などで、別の姿勢でも同じくらい一致する）
    public var isAmbiguous: Bool
    public var timestamp: Date
}

/// 点群同士の位置合わせ
public enum SceneRegistration {
    /// 自端末の点群 `local` を基準端末の点群 `reference` に重ねる変換を求める。
    ///
    /// - Parameters:
    ///   - local: 自端末ワールド座標の点群
    ///   - reference: 基準端末ワールド座標の点群
    ///   - initialGuess: 既知の近似値（前回の推定値や、手で合わせた行列など）。`nil` なら大域探索する
    /// - Returns: 点が足りないなど推定できないときは `nil`
    public static func align(
        local: PointCloud,
        reference: PointCloud,
        initialGuess: simd_float4x4? = nil,
        configuration c: RegistrationConfiguration = .init()
    ) -> AlignmentResult? {
        let source = local.voxelDownsampled(voxelSize: c.sourceVoxelSize)
        let targetCloud = reference.voxelDownsampled(voxelSize: c.targetVoxelSize)
        guard source.count >= c.icp.minimumCorrespondences, targetCloud.count >= c.icp.minimumCorrespondences else {
            return nil
        }
        let target = RegistrationTarget(targetCloud)

        if let initialGuess {
            let result = ICP.align(source: source, target: target, initial: initialGuess, configuration: c.icp)
            return AlignmentResult(
                referenceFromLocal: result.transform,
                quality: result.quality,
                method: .refinement,
                confidence: 1,
                isAmbiguous: false,
                timestamp: Date()
            )
        }

        let candidates = GlobalAlignment.search(source: source, target: target, configuration: c.global, icp: c.icp)
        guard let best = candidates.first else { return nil }
        let result = ICP.align(source: source, target: target, initial: best.transform, configuration: c.icp)

        // 最良の候補と姿勢が異なる次点（対称な部屋での取り違えの可能性）と比べる
        let probes = source.probePoints
        let informative = GlobalAlignment.informativeSubset(source).subsampled(maximumCount: 3000).points
        func score(_ m: simd_float4x4) -> Float {
            ICP.consistency(
                source: informative, target: target, transform: m,
                inlierDistance: c.icp.evaluationDistance, normalAgreement: c.icp.normalAgreement
            ).score(conflictPenalty: c.global.conflictPenalty)
        }
        var confidence: Float = 1
        for alternative in candidates.dropFirst().prefix(3)
        where PoseDifference.maximumDisplacement(from: result.transform, to: alternative.transform, at: probes) > 0.3 {
            let refinedAlternative = ICP.align(source: source, target: target, initial: alternative.transform, configuration: c.icp)
            // 詰めると最良と同じ姿勢に収束した候補は、別の解ではない
            guard PoseDifference.maximumDisplacement(from: result.transform, to: refinedAlternative.transform, at: probes) > 0.1
            else { continue }
            let bestScore = score(result.transform)
            let otherScore = score(refinedAlternative.transform)
            confidence = bestScore > 0 ? max(0, min(1, 1 - max(0, otherScore) / bestScore)) : 0
            break
        }
        let ambiguous = confidence < c.minimumConfidence
        return AlignmentResult(
            referenceFromLocal: result.transform,
            quality: result.quality,
            method: .global,
            confidence: confidence,
            isAmbiguous: ambiguous,
            timestamp: Date()
        )
    }
}
