# ソースコードのクリーンインストール

## サポート範囲

本製品の正式なサポート対象は、**出荷時にセットアップ済みのKhepri搭載NUCでの使用**です。
対象製品型番は `TR-Khepri01` です。

本手順は、開発者および復旧作業担当者向けの参考情報です。現時点では、顧客による本手順の実行および実行後の環境は**サポート対象外**です。通常利用では実行しないでください。
再構築や復旧作業の相談窓口は [お問い合わせフォーム](https://techno-road.com/mail.html) です。

## 概要
出荷時のNUCには、必要なソフトウェアをインストール済みです。
本手順は、開発・復旧作業でソフトウェア環境の再構築が必要な場合に使用します。

## 実行前提
本手順は、Khepri搭載NUC上でクリーンインストールを行う場合を想定しています。

- 対応環境: Ubuntu 24.04 LTS / ROS 2 Jazzy
- `sudo`を実行できるユーザーでログインしていること
- インターネットへ接続できること
- GitHub、ROS、Intel RealSense、Livox関連のリポジトリやパッケージ配布元へアクセスできること
- `~/khepri_slams` に本リポジトリを配置すること
- MID360ケーブル口の右に記載されているシリアルナンバー下2桁を確認できること

## 影響範囲
`scripts/install.sh` は、ソースコードのビルドだけでなく、OSやユーザー環境の設定も変更します。既に別用途で使用している環境で実行する場合は注意してください。

主な変更内容は以下の通りです。

- `/etc/xrdp/startwm.sh` にリモートデスクトップ用の設定を追加
- `/swap.img` を作り直し、スワップサイズを16GBに設定
- ユーザー `khepri` を `dialout` グループへ追加
- aptリポジトリを追加し、ROS Jazzy、RealSense SDK、Livox SDK、各種依存パッケージをインストール
- `~/Livox-SDK2`、`~/khepri_env`、`~/khepri_slams/src` 以下に関連ソースや仮想環境を作成
- `~/.bashrc` にROS環境設定、Python仮想環境の有効化、作業ディレクトリ移動、aliasを追加
- MID360関連設定ファイル内のIPアドレスを更新
- `colcon build` により `~/khepri_slams/build`、`~/khepri_slams/install`、`~/khepri_slams/log` を作成または更新

## リポジトリのクローン
後で実行するスクリプトが　`~/khepri_slams` という配置を想定しているため、次の通りに行ってください。
```
$ cd ~/
$ git clone https://github.com/technoroad/khepri_slams.git --recursive
```

## インストール
スクリプト`install.sh`を使用してインストールすることが可能です。
※ MID360ケーブル口の右に記載されているシリアルナンバーの下２桁を使用します
```
$ chmod +x ~/khepri_slams/scripts/install.sh
$ ~/khepri_slams/scripts/install.sh MID360シリアルナンバーの下２桁
```
completed!の文字が出力されたら完了。  
![インストール完了画面](img/completed.jpeg)


## IPアドレスの設定
IPアドレスを192.168.1.203に設定し、再起動する。
