# 事前地図を固定した自己位置推定（統合型）

FAST-LIO の ikd-tree に事前地図を読み込んで固定し，毎スキャン事前地図に合わせる．guidedog_localization の NDT は
初期位置合わせ・破綻時の再初期化・低頻度の監視に使う．以下，「測った結果」と「推測（未確認）」を分けて書く．

## 段階 0：設計（コードは変更していない，2026/12/14）

### 0-1. 外部パラメータ（base_link→IMU）を 1 か所に持つ

今その値が書かれている場所（調べた結果）：
- guide_dog_robot の slam.launch.py（静的 TF map→camera_init と body→base_link）
- guidedog_localization の raw_bag_test.launch.py（引数 ci_*・bl_* の既定値）と bag_test.launch.py（直書き）
- FAST_LIO/test/init_pose の試験スクリプト，prepare_map の `--tf`（README の例は誤った値 `0.3 0.0 0.1 0 15 0`）
- `mapping.init_pos`・`init_rpy_deg` は今どの launch からも使われていない（試験スクリプトだけ）．
- LiDAR→IMU（`mapping.extrinsic_T/R`）は mid360.yaml にあり，TF には出ていない．

| | 案 A：FAST-LIO に `extrinsic.base_to_imu` を持たせる | 案 B：静的 TF だけに書き，FAST-LIO が起動時に引く |
|---|---|---|
| 値の置き場所 | mid360.yaml（LiDAR→IMU と同じファイル） | launch（静的 TF） |
| 静的 TF | FAST-LIO が body→base_link を static broadcaster で出す（あわせて body→LiDAR も出せる） | launch の static_transform_publisher |
| 地図作成モードの初期姿勢 | base_to_imu から計算（今の init_pos・init_rpy_deg に同じ値を入れたのと同じ） | 引いた TF から計算 |
| 起動の順番 | 依存なし．使う側（guidedog_localization）は TF を待てばよい | FAST-LIO が TF を待つ必要がある．IMU の初期化の前に値が要るので，待つ処理と時間切れの扱いが要る．sim time では /clock が来る前に引くことになる |
| 単体の試験（fastlio_mapping を直接起動） | そのまま動く | 静的 TF のノードを別に起動しないと動かない |
| init_pos・init_rpy_deg との互換 | 残す（既定 0）．両方が 0 でないのに base_to_imu も有効なら，起動時にエラーで止める | 残せるが，TF とどちらを使うかの規則が要る |

**推奨：案 A．** 起動の順番に依存せず，FAST-LIO 単体でも試験できる．静的 TF も同じ値から出すので，値が 1 か所になる．
- 新しいパラメータ：`extrinsic.base_to_imu.enable`（既定 false），`.xyz`，`.rpy_deg`，`extrinsic.publish_static_tf`（既定 false）．
- 既定値では従来どおり（world = 起動時の IMU，静的 TF は出さない）．
- 地図作成モードで enable のとき：初期姿勢 = T_base_imu（world = 起動時の base_link，取り付けの 15° だけ補正．今の map の定義と同じ）．
- 自己位置推定モード：受け取った T_map_base から T_map_imu = T_map_base · T_base_imu．
- guidedog_localization は生の点群を base_link に直すのに TF（base_link→LiDAR）を引く．そのため FAST-LIO が body→LiDAR
  （mid360.yaml の extrinsic_T/R）も静的 TF で出す．

### 0-2. 座標系の名前をパラメータにする
- 直書きは laserMapping.cpp の 11 か所（"camera_init" 9 か所，"body" 2 か所．すべてグローバル関数の中）．
- `frames.world`（既定 "camera_init"），`frames.body`（既定 "body"）をコンストラクタで読み，グローバルの文字列に入れて使う．
- `localization.enable` が true のときは，`frames.world` の既定を "map" にする（明示的に指定されていればその値）．

### 0-3. odom フレームを残すか
使う側（調べた結果）：
- go2_trajectory_tracker：`pose_source: odom`，`odom_topic: /odom_base`．/localization/odom も /localization/status も読んでいない．
- /odom_base は guidedog_odometry の base_odom_node が TF の map→base_link（50 Hz）から作る．
- 実機の起動（slam.launch.py）には guidedog_localization が入っておらず，FAST-LIO（地図作成モード）＋静的 TF map→camera_init＋base_odom_node．
- guidedog_localization の RViz 設定は Fixed Frame が map．/localization/odom を表示．
- ocs2 のコントローラーは /odom トピックを出すが，TF は出さない（base_link の親の衝突はない）．

**提案：統合型では odom フレームを使わない．** TF は map →（FAST-LIO）body →（静的）base_link．
- base_odom_node（/odom_base）と経路追従は，TF の map→base_link を見るので変更なしで動く．
- 分離型では今のまま odom を使う（guidedog_localization が map→odom を出す）．
- odom は「連続でドリフトする座標系」だが，統合型には連続な推定が別にないので，恒等変換の odom を置いても情報は増えない（未確認：これを前提にしている使う側は見つからなかった）．

### 0-4. guidedog_localization の構造
- 新しいモード `mode: fastlio_prior_map`（既定は今の `separate`）．
- 初期化：生の /livox/lidar（PointCloud2，LiDAR 座標系．bag 2 で 500 フレーム）を静止中に 20 フレーム重ね，
  TF base_link→LiDAR で base_link 座標系に直し，今の initialAlign（全周探索，2 位との差の判定）にかける．
  T_odom_base = 単位行列とみなせば，今の initialize() がそのまま T_map_base を返す．
  - 必要な前処理：原点の点（0,0,0）と近すぎる点（FAST-LIO の blind 0.5 m．Go2 の体の点）を除く．静止中なので歪み補正は要らない．
  - 使えるか（推測，未確認）：今の初期化の入力は /cloud_registered（FAST-LIO が間引いた点）なので，生の点の方が点は多い．
    間引き 0.25 m の後の点の数は同程度と考えている．段階 2 で，記録した生の点で今の初期化の結果と比べる．
- 監視用の NDT：統合型では /cloud_registered が map 座標系になる．今のコードは点群を TF で odom_frame に直してから使うので，
  odom_frame を map にすれば，初期値を単位行列として合わせ，補正量 = FAST-LIO の姿勢との食い違い，として使える．
  - 限界（推測，未確認）：/cloud_registered は FAST-LIO の姿勢で地図に置いた点なので，FAST-LIO が局所解に落ちた場合，
    NDT も同じ局所解の近くから始まり，同じところに収束しうる．一致率の低下と補正量の両方を見る必要がある．
- 出力：/localization/odom は /Odometry（map→body）を base_link に直して出す．map→odom の補正と平滑化は使わない．

### 0-5. 以下の段階で問題になりそうな点
1. **（測った結果）publish_odometry の共分散の位置と回転が入れ替わっている．** 状態の並びは pos(0〜2)，rot(3〜5)
   （use-ikfom.hpp）なのに，ROS の位置の行に P の 3〜5 行目（回転）を入れている．加えて，送出の後に書き込むので，
   出ている共分散は 1 スキャン前のもの．段階 3 で直す（修正案：ROS の (x,y,z,rx,ry,rz) に P の (0..2, 3..5) を対応させる．
   回転の共分散は FAST-LIO の回転の誤差の定義（右からの摂動）のまま出すことを明記する）．
2. **初期位置を待つ間の状態の漂流（推測，未確認）．** 指示では Process() の後に return するので，その間も IMU で状態の予測が進み，
   rot は角速度のバイアスの残りの分だけ回る．grav = R_map_imu · rotᵀ · grav は「待っている間に rot が回っていない」ことを前提にしている．
   案：待っている間は毎スキャン rot・vel・pos を IMU の初期化直後の値に戻す（静止している前提．起動は毎回静止なので満たす）．
   もしくは IMU 座標系の重力を IMU の初期化時の値（−mean_acc）で持つ．
3. **最初の初期化での roll・pitch の確認に要る「map 座標系での重力」の出所．** 段階 2 の基準値は最初の初期化の後にしか得られない．
   最初の確認には，地図を作ったときの重力（bag 1 の静止中の加速度を map に直したもの．測った値では map の上向きは roll −0.21°・pitch 2.29° 傾いている）
   が要る．案：地図と一緒に `map_gravity`（map 座標系での単位ベクトル）を params.yaml（または地図の横のファイル）に持つ．
4. **決定性（推測，未確認）．** guidedog_localization の処理は壁時計で動くので，初期位置が FAST-LIO に届くスキャンは走らせるたびに変わりうる．
   そのため「同じ条件で 2 回走らせて RMS 1 mm 以下」が統合型では満たせないおそれがある．
   案：試験用に FAST-LIO 側で `localization.initial_pose`（パラメータで初期位置を与え，決まったスキャンで適用する）を持ち，
   決定性の確認はそれで行う．NDT を通す試験（試験 2 など）は決定性の判定から外すか，判定をどうするか決めていただきたい．
5. **LOST のときに経路追従が止まらない（調べた結果）．** 経路追従は /localization/status を読んでいない．止まるのは /odom_base が
   0.5 s 来ないとき，位置の誤差が 1 m を超えたとき，などだけ．統合型では FAST-LIO が TF を出し続けるので，LOST でも /odom_base は止まらない．
   経路追従の改修は範囲外なので，案：LOST の間は FAST-LIO の TF の送出を止める（/odom_base が途切れ，0.5 s で経路追従が止まる）．
   これは FAST-LIO 側にパラメータで入れる（既定は今どおり送り続ける）．
6. **事前地図の間引き（測った結果）．** filter_size_map（0.5 m）で間引くと 12793 点 → 3017 点（24%）．最近傍の距離の中央値は
   0.14 m → 0.38 m．FAST-LIO の照合の条件（近傍 5 点が √5 m 以内）は間引きの前後とも全点で満たす（5 番目の近傍の中央値 0.24 m → 0.57 m）．
   点が疎になると面の当てはめが粗くなる（推測，未確認）ので，段階 1 で `localization.map_voxel`（既定 = filter_size_map）を持ち，
   0.5 m と間引かない場合の両方を試験 1・8 で比べたい．
7. **raw bag の /tf_static（調べた結果）．** bag 2 には map→camera_init と body→base_link（正しい値）が入っている．統合型で
   FAST-LIO が map→body を出すと，これと一緒に流すと TF が二重になる．試験では今までどおり /livox/lidar と /livox/imu だけを流す．
8. **twist の座標系．** /Odometry の child は body（IMU）なので twist は body 座標系．/localization/odom（child base_link）では，
   base_link の位置での速度を base_link 座標系に回して出す（R_base_imu を掛ける．pitch 15° の分）．
9. **リセットのときの IMU の処理の内部状態．** UndistortPcl は前のスキャンの終わり（last_lidar_end_time_）からつなげて予測するので，
   状態を差し替えても次のスキャンはそのまま処理できる（コードを読んだ結果）．ただし acc_s_last（world 座標系の加速度）は古い rot で
   計算されているので，リセット直後の 1 スキャンだけ歪み補正がずれる（推測，未確認）．
10. **/fast_lio/initial_pose の QoS．** guidedog_localization が先に送ると取りこぼすので reliable・transient local（depth 1）にする．
   FAST-LIO を再起動したときに古い初期位置を受け取らないよう，FAST-LIO の起動時刻より前のスタンプは無視する．

### 0-6. 作業ブランチの確認（調べた結果）
- FAST-LIO：`git fetch` の後，jetson-perf-mid360-pointcloud2 と origin/jetson-perf-mid360-pointcloud2 はどちらも c792622
  （`git status`：`## jetson-perf-mid360-pointcloud2...origin/jetson-perf-mid360-pointcloud2`，ahead/behind なし）．
  `git ls-remote`（SSH）でもリモートの先頭は c792622．前回の 8 コミット（899a868〜c792622）はすべて origin にある．
- そこから feature/prior-map-localization を作った．未コミットの config/mid360.yaml（map_file_path の絶対パス）は，切り替えた後も
  作業ツリーに残っている（`git diff` で同じ 1 行の差）．
- guidedog_localization：main（889b1a0，c111807，2ffa305．作業ツリーに変更なし）から feature/prior-map-localization を作った．
