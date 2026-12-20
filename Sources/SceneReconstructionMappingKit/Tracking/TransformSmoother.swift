//
//  TransformSmoother.swift
//  SceneReconstructionMappingKit
//

import Foundation
import simd

/// 推定値が更新されても表示中のコンテンツが急に動かないよう、表示用の変換を目標へゆっくり近づける
public struct TransformSmoother: Sendable {
    public struct Configuration: Sendable {
        /// 目標へ近づく時定数 (s)
        public var timeConstant: Double = 1.0
        /// 動く速さの上限 (m/s)。注目点（pivot）の動きで測る
        public var maximumLinearSpeed: Float = 0.08
        /// 回る速さの上限 (rad/s)
        public var maximumAngularSpeed: Float = 4 * .pi / 180
        /// 止まっている状態から動き始めるずれ (m)。これ未満の補正は表示に反映しない
        public var startDistance: Float = 0.004
        public var startAngle: Float = 0.2 * .pi / 180
        /// 動いている状態から止まるずれ (m)
        public var stopDistance: Float = 0.0005
        public var stopAngle: Float = 0.02 * .pi / 180
        /// これを超えるずれは、ゆっくり動かさず即座に切り替える（再位置合わせなど）
        public var snapDistance: Float = 1.0
        public var snapAngle: Float = 20 * .pi / 180

        public init() {}
    }

    public var configuration: Configuration
    /// 表示用の変換
    public private(set) var presented: simd_float4x4?
    /// 目標へ移動中
    public private(set) var isMoving = false

    public init(configuration: Configuration = .init()) {
        self.configuration = configuration
    }

    public mutating func reset() {
        presented = nil
        isMoving = false
    }

    /// 即座に目標へ切り替える
    public mutating func snap(to target: simd_float4x4) {
        presented = target
        isMoving = false
    }

    /// 1 フレーム進める
    ///
    /// - Parameters:
    ///   - target: 目標の変換
    ///   - pivot: 動きを測る注目点（変換前の座標）。ユーザーの位置など
    ///   - deltaTime: 経過時間 (s)
    @discardableResult
    public mutating func step(toward target: simd_float4x4, pivot: SIMD3<Float>, deltaTime: Double) -> simd_float4x4 {
        let c = configuration
        guard let current = presented else {
            snap(to: target)
            return target
        }
        let diff = PoseDifference(from: current, to: target, pivot: pivot)
        if diff.displacement > c.snapDistance || diff.angle > c.snapAngle {
            snap(to: target)
            return target
        }
        if !isMoving {
            guard diff.displacement > c.startDistance || diff.angle > c.startAngle else { return current }
            isMoving = true
        }
        if diff.displacement <= c.stopDistance && diff.angle <= c.stopAngle {
            snap(to: target)
            return target
        }

        let dt = Float(max(0, deltaTime))
        var fraction = Float(1 - exp(-max(0, deltaTime) / max(1e-3, c.timeConstant)))
        if diff.displacement > 0 { fraction = min(fraction, c.maximumLinearSpeed * dt / diff.displacement) }
        if diff.angle > 0 { fraction = min(fraction, c.maximumAngularSpeed * dt / diff.angle) }
        let next = interpolatePose(current, target, fraction: fraction, pivot: pivot)
        presented = next
        return next
    }
}
