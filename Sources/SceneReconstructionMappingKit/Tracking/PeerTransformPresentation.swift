//
//  PeerTransformPresentation.swift
//  SceneReconstructionMappingKit
//

import Foundation
import Synchronization
import simd

/// 画面に出す「相手の端末の座標 → 自端末の座標」の変換。相手ごとに、推定値へゆっくり追従する。
/// どのスレッドからでも読み書きできる。
///
/// Metal / CompositorServices の描画スレッドからは、毎フレーム `advance(deltaTime:)` を 1 回呼び、
/// 返された `localFromPeer[持ち主]` を、その端末が置いたコンテンツのモデル行列に掛ける。
public final class PeerTransformPresentation: Sendable {
    /// ある瞬間の表示用の変換
    public struct Snapshot: Sendable {
        /// 相手の端末の座標 → 自端末の座標。位置合わせ済みの相手だけを含む
        public var localFromPeer: [String: simd_float4x4]
        /// 目標へ移動中の相手
        public var settlingPeers: Set<String>
    }

    private struct Entry {
        var smoother: TransformSmoother
        /// 目標（最新の推定値、相手の座標 ← 自端末の座標）
        var target: simd_float4x4
        /// 表示中（相手の座標 ← 自端末の座標）
        var presented: simd_float4x4
    }

    private struct State {
        var configuration: TransformSmoother.Configuration
        var entries: [String: Entry] = [:]
        /// アプリが指定した注目点（自端末座標）
        var pivotOverride: SIMD3<Float>?
        /// ローカルマップの中心
        var defaultPivot: SIMD3<Float> = .zero

        var snapshot: Snapshot {
            Snapshot(
                localFromPeer: entries.mapValues { $0.presented.rigidInverse },
                settlingPeers: Set(entries.filter { $0.value.smoother.isMoving }.keys)
            )
        }
    }

    private let state: Mutex<State>

    init(configuration: TransformSmoother.Configuration) {
        state = Mutex(State(configuration: configuration))
    }

    /// 1 フレーム進めて、表示用の変換を返す（どのスレッドからでも呼べる。1 フレームに 1 回だけ呼ぶ）
    @discardableResult
    public func advance(deltaTime: TimeInterval) -> Snapshot {
        state.withLock { s in
            let pivot = s.pivotOverride ?? s.defaultPivot
            for key in s.entries.keys {
                let target = s.entries[key]!.target
                s.entries[key]!.presented = s.entries[key]!.smoother.step(toward: target, pivot: pivot, deltaTime: deltaTime)
            }
            return s.snapshot
        }
    }

    /// 現在の表示用の変換（進めない）
    public var current: Snapshot { state.withLock { $0.snapshot } }

    /// 相手 1 台分の、現在の表示用の変換（相手の端末の座標 → 自端末の座標）。位置合わせ前なら `nil`
    public func localFromPeer(_ peer: String) -> simd_float4x4? {
        state.withLock { $0.entries[peer]?.presented.rigidInverse }
    }

    /// 動きを測る注目点（自端末座標）。`nil` ならローカルマップの中心。どのスレッドからでも設定できる
    public var pivot: SIMD3<Float>? {
        get { state.withLock { $0.pivotOverride } }
        set { state.withLock { $0.pivotOverride = newValue } }
    }

    // MARK: PeerCoordinateSolver から

    /// 目標（相手の座標 ← 自端末の座標）を更新する。`snaps` なら即座に切り替える。`nil` なら相手を取り除く
    func setTarget(_ target: simd_float4x4?, for peer: String, snaps: Bool = false) {
        state.withLock { s in
            guard let target else {
                s.entries.removeValue(forKey: peer)
                return
            }
            if !snaps, var entry = s.entries[peer] {
                entry.target = target
                s.entries[peer] = entry
            } else {
                var smoother = TransformSmoother(configuration: s.configuration)
                smoother.snap(to: target)
                s.entries[peer] = Entry(smoother: smoother, target: target, presented: target)
            }
        }
    }

    func setDefaultPivot(_ pivot: SIMD3<Float>) {
        state.withLock { $0.defaultPivot = pivot }
    }

    var defaultPivot: SIMD3<Float> { state.withLock { $0.defaultPivot } }

    func setConfiguration(_ configuration: TransformSmoother.Configuration) {
        state.withLock { s in
            s.configuration = configuration
            for key in s.entries.keys { s.entries[key]!.smoother.configuration = configuration }
        }
    }
}
