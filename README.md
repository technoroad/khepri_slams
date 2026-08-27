<div align="center">

# Khepri

**3D SLAM開発用小型ローバー**

**製品型番: TR-Khepri01**

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)　[![ROS 2: Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](#4-サポート)

</div>

----------

## 1. 本製品について

Khepri は、株式会社テクノロードから販売している、3D SLAM の評価・開発をすぐに始められる小型ローバーです。

出荷時にセットアップ済みの NUC を搭載しており、組立と電源投入後に、3D SLAMの確認を進められます。

本リポジトリでは、Khepri で使用する ROS 2 パッケージ、各種セットアップ情報、3D SLAM のサンプル動作手順をまとめています。RealSense(RGB-D) と MID360(3D LiDAR) を用いた複数の SLAM 構成を試せます。

[![動画を見る](https://img.youtube.com/vi/vuqQR7Bu6yU/0.jpg)](https://www.youtube.com/watch?v=vuqQR7Bu6yU)

画像click でyoutubeへ

## 2. マニュアル一覧

## 2. 1 必須マニュアル
1. バッテリの安全使用
    [doc/01battery.md](doc/01battery.md)
    最初の読んでください。
    リポバッテリとモバイルバッテリの安全な使用、充電、保管方法について。
2. 初期セットアップ
    [doc/02InstructionManual.md](doc/02InstructionManual.md)
    組立から初期動作確認の手順。

3. SLAMのサンプル
    [doc/03slam.md](doc/03slam.md)
    初期セットアップ後に参照してください。
    各アルゴリズムのサンプルを記載しています。
    - RTAB-Map
    - lidar_slam_ros2
    - FAST_LIO

## 2.2 付属マニュアル

1. Khepri_4WDマイコン・モータドライバ基板の資料
    [doc/04Khepri_4WD.md](doc/04Khepri_4WD.md)
    車体制御用のマイコン・モータドライバの説明書。
    通常使用では不要ですが、マイコン制御を調整したい場合に参考にしてください。

2. ソースのクリーンインストール法（開発者・復旧作業向け）
    [doc/05clean.md](doc/05clean.md)
    **本手順は通常利用では実行せず、再構築が必要な場合に開発者または復旧作業担当者が参照してください**。


## 3. ディレクトリ概要

- `doc/`
    取扱説明書、クリーンインストール手順、SLAMサンプル手順、配線図、説明画像などのドキュメントを格納しています。
- `src/`
    ROS 2パッケージを格納しています。ロボットのURDF、ドライバー、SLAM起動用launch、Navigation設定、点群処理補助パッケージなどが含まれます。
- `scripts/`
    クリーンインストールや環境設定に使用する、開発者・復旧作業向けのスクリプトを格納しています。通常は出荷時に実行済みのため、利用者は実行しないでください。

## 4. サポート
- 正式サポート対象は、出荷時にセットアップ済みのKhepri搭載NUCでの使用です。
- 製品型番: `TR-Khepri01`
- 問い合わせ先: [お問い合わせフォーム](https://techno-road.com/mail.html)

## 5. ライセンス
- Khepri独自のコードおよびドキュメントは [MIT License](LICENSE.md) で公開しています。リポジトリ内に含まれる第三者由来のファイルは、各ファイルおよび同梱のNOTICEに記載されたライセンスに従います。外部依存ソフトウェアは、それぞれのリポジトリに記載されたライセンスに従います。
