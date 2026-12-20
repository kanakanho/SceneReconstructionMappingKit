//
//  SharedSpacePresentation.swift
//  SceneReconstructionMappingKit
//

import Foundation
import Synchronization
import simd

/// 画面に出す「自端末 ↔ 共有座標」の変換。どのスレッドからでも読み書きできる。
///
/// Metal / CompositorServices の描画スレッドからは、毎フレーム `advance(deltaTime:)` を呼んで、
/// 返された `localFromReference` を共有コンテンツのモデル行列に掛ける。
/// RealityKit の `SharedSpaceRootSystem` も内部でこれを使う。
///
/// `advance(deltaTime:)` は 1 フレームに 1 回だけ呼ぶ（複数の場所から呼ぶと、その分速く動く）。
public final class SharedSpacePresentation: Sendable {
    /// ある瞬間の表示用の変換
    public struct Snapshot: Sendable, Equatable {
        /// 自端末 → 共有座標
        public var referenceFromLocal: simd_float4x4
        /// 共有座標 → 自端末。共有コンテンツの親に適用する
        public var localFromReference: simd_float4x4
        /// 目標へ移動中
        public var isSettling: Bool
    }

    private struct State {
        var smoother: TransformSmoother
        /// 目標（最新の推定値）。未推定なら `nil`
        var target: simd_float4x4?
        var presented = matrix_identity_float4x4
        /// アプリが指定した注目点
        var pivotOverride: SIMD3<Float>?
        /// ローカルマップの中心
        var defaultPivot: SIMD3<Float> = .zero

        var snapshot: Snapshot {
            Snapshot(referenceFromLocal: presented, localFromReference: presented.rigidInverse, isSettling: smoother.isMoving)
        }
    }

    private let state: Mutex<State>

    init(configuration: TransformSmoother.Configuration) {
        state = Mutex(State(smoother: TransformSmoother(configuration: configuration)))
    }

    /// 1 フレーム進めて、表示用の変換を返す（どのスレッドからでも呼べる）
    @discardableResult
    public func advance(deltaTime: TimeInterval) -> Snapshot {
        state.withLock { s in
            if let target = s.target {
                s.presented = s.smoother.step(toward: target, pivot: s.pivotOverride ?? s.defaultPivot, deltaTime: deltaTime)
            }
            return s.snapshot
        }
    }

    /// 現在の表示用の変換（進めない）
    public var current: Snapshot { state.withLock { $0.snapshot } }

    /// 動きを測る注目点（自端末座標）。`nil` ならローカルマップの中心。どのスレッドからでも設定できる
    public var pivot: SIMD3<Float>? {
        get { state.withLock { $0.pivotOverride } }
        set { state.withLock { $0.pivotOverride = newValue } }
    }

    // MARK: SharedCoordinateSpace から

    /// 目標を更新する。`snaps` なら即座に切り替える
    func setTarget(_ target: simd_float4x4?, snaps: Bool = false) {
        state.withLock { s in
            s.target = target
            guard let target else {
                s.smoother.reset()
                s.presented = matrix_identity_float4x4
                return
            }
            if snaps {
                s.smoother.snap(to: target)
                s.presented = target
            }
        }
    }

    func setDefaultPivot(_ pivot: SIMD3<Float>) {
        state.withLock { $0.defaultPivot = pivot }
    }

    var defaultPivot: SIMD3<Float> { state.withLock { $0.defaultPivot } }

    func setConfiguration(_ configuration: TransformSmoother.Configuration) {
        state.withLock { $0.smoother.configuration = configuration }
    }
}
