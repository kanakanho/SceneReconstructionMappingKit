// swift-tools-version: 6.2

import PackageDescription

let package = Package(
    name: "SceneReconstructionMappingKitRPC",
    platforms: [
        // ImmersiveRPCKit が visionOS 専用のため
        .visionOS(.v26)
    ],
    products: [
        // SceneReconstructionMappingKit のメッシュ同期を ImmersiveRPCKit で送受信する
        .library(
            name: "SceneReconstructionMappingKitRPC",
            targets: ["SceneReconstructionMappingKitRPC"]
        )
    ],
    dependencies: [
        .package(path: "../.."),
        // ImmersiveRPCKit を手元で同時に開発するときは、次の行に置き換える:
        // .package(path: "../../../ImmersiveRPCKit"),
        .package(url: "https://github.com/kanakanho/ImmersiveRPCKit.git", from: "0.1.0"),
    ],
    targets: [
        .target(
            name: "SceneReconstructionMappingKitRPC",
            dependencies: [
                .product(name: "SceneReconstructionMappingKit", package: "SceneReconstructionMappingKit"),
                .product(name: "ImmersiveRPCKit", package: "ImmersiveRPCKit"),
            ]
        ),
        .testTarget(
            name: "SceneReconstructionMappingKitRPCTests",
            dependencies: ["SceneReconstructionMappingKitRPC"]
        ),
    ]
)
