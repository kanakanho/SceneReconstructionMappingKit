//
//  AlignmentFilter.swift
//  SceneReconstructionMappingKit
//

import simd

/// 新しい位置合わせ結果を採用するかどうかの基準
public struct AlignmentAcceptancePolicy: Sendable {
    /// fitness の下限
    public var minimumFitness: Float = 0.3
    /// RMSE の上限 (m)
    public var maximumRMSE: Float = 0.03
    /// 対応点数の下限
    public var minimumInliers = 150
    /// 曖昧な大域探索の結果を採用しない
    public var rejectsAmbiguousResults = true

    /// 現在の推定値からのずれがこれを超える結果は「飛び」とみなし、すぐには採用しない (m)。
    /// ずれはローカルマップの範囲内でコンテンツが動く最大距離で測る
    public var jumpDisplacement: Float = 0.15
    /// 回転の差がこれを超える結果も「飛び」とみなす (rad)
    public var jumpAngle: Float = 5 * .pi / 180
    /// 「飛び」を採用するのに必要な、互いに一致する連続した結果の数
    public var confirmationsRequired = 3
    /// 連続した「飛び」の結果が一致しているとみなす許容差 (m)
    public var confirmationTolerance: Float = 0.05

    /// 小さな更新を推定値に混ぜる割合 (0...1)。小さいほど揺れに強く、追従は遅い
    public var fusionGain: Float = 0.35

    public init() {}
}

/// 位置合わせ結果の採否
public enum AlignmentDecision: Sendable, Equatable {
    public enum RejectionReason: String, Sendable {
        case lowFitness, highRMSE, tooFewInliers, ambiguous
    }

    /// 初回の採用
    case initialized
    /// 小さな補正を推定値に混ぜた
    case fused
    /// 確認がとれた「飛び」を採用した（再位置合わせ）
    case relocalized
    /// 「飛び」の確認待ち（現在の数）
    case awaitingConfirmation(Int)
    case rejected(RejectionReason)
}

/// 位置合わせ結果をふるいにかけ、推定値を安定させる。
///
/// - 品質の低い結果は捨てる
/// - 小さな補正は指数平滑で混ぜる（ICP の揺れを抑える）
/// - 大きな補正は、同じ答えが続いたときだけ採用する（1 回の誤収束でコンテンツが飛ばないように）
struct AlignmentFilter {
    private(set) var estimate: simd_float4x4?
    private var pending: [simd_float4x4] = []

    mutating func reset() {
        estimate = nil
        pending.removeAll()
    }

    /// 既知の推定値から始める（ホストの引き継ぎなど）
    mutating func seed(_ transform: simd_float4x4) {
        estimate = transform
        pending.removeAll()
    }

    /// - Parameter probes: ずれを測る点（自端末の座標、ローカルマップの範囲）
    mutating func consider(
        _ result: AlignmentResult,
        probes: [SIMD3<Float>],
        policy p: AlignmentAcceptancePolicy,
        skipsConfirmation: Bool = false
    ) -> AlignmentDecision {
        let q = result.quality
        if q.fitness < p.minimumFitness { return .rejected(.lowFitness) }
        if q.rmse > p.maximumRMSE { return .rejected(.highRMSE) }
        if q.inlierCount < p.minimumInliers { return .rejected(.tooFewInliers) }
        if result.isAmbiguous && p.rejectsAmbiguousResults { return .rejected(.ambiguous) }

        let candidate = result.referenceFromLocal
        guard let current = estimate else {
            estimate = candidate
            pending.removeAll()
            return .initialized
        }

        let displacement = PoseDifference.maximumDisplacement(from: current, to: candidate, at: probes)
        let angle = rotationAngle(from: current.rotation, to: candidate.rotation)
        let pivot = probes.first ?? .zero

        if displacement <= p.jumpDisplacement && angle <= p.jumpAngle {
            pending.removeAll()
            estimate = interpolatePose(current, candidate, fraction: p.fusionGain, pivot: pivot)
            return .fused
        }

        if skipsConfirmation {
            estimate = candidate
            pending.removeAll()
            return .relocalized
        }

        // 「飛び」: 直前の候補と一致していなければ数え直す
        if let last = pending.last,
            PoseDifference.maximumDisplacement(from: last, to: candidate, at: probes) > p.confirmationTolerance
        {
            pending.removeAll()
        }
        pending.append(candidate)
        guard pending.count >= p.confirmationsRequired else { return .awaitingConfirmation(pending.count) }
        estimate = candidate
        pending.removeAll()
        return .relocalized
    }
}
