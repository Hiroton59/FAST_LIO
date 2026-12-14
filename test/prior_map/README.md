# 事前地図を固定した自己位置推定（統合型）

FAST-LIO の ikd-tree に事前地図を読み込んで固定し，毎スキャン事前地図に合わせる．guidedog_localization の NDT は
初期位置合わせ・破綻時の再初期化・低頻度の監視に使う．以下，「測った結果」と「推測（未確認）」を分けて書く．

## まとめ（段階 0〜5，2026/12/14）
**構成**（実機は guide_dog_robot の `slam.launch.py localization_mode:=prior_map`）
```
/livox/lidar, /livox/imu → FAST-LIO（ikd-tree に事前地図を固定）── TF map→body，/Odometry，/fast_lio/health
                              │  静的 TF body→base_link，body→livox_frame（extrinsic.publish_static_tf）
                              ↑ /fast_lio/initial_pose（初期化・リセット）        ↓ /cloud_registered，/Odometry，/livox/lidar
                           guidedog_localization（fastlio_prior_map）：静止中の NDT で初期化，1 Hz（異常時 5 Hz）の検査，
                              LOST で探索してリセット → /localization/status（OK / DEGRADED / LOST），localization/odom
base_odom_node：TF map→base_link → /odom_base → go2_trajectory_tracker
```
FAST-LIO は /localization/status を読み，stop_tf_on に当たる status の間は TF map→body を止める．重力とバイアスの控えは FAST-LIO が持つ．

**実機向けの推奨値**（slam.launch.py の prior_map の既定）：`stop_tf_on: degraded`，`reset.require_stationary: true`，`localization.map_voxel: 0`，
地図は map_level2（guide_dog_robot の `guidedog_localization/maps/map_level2.pcd`，重力の向きは `.yaml`）．初期化は静止して起動し，失敗したら RViz の 2D Pose Estimate．

**試験の結果**（bag 2，1 倍速．詳細は各段階の節）

| 項目 | 結果 | 判定 |
|---|---|---|
| 既定値（enable false）の出力が改修前と同じ（1-4，2-5，3-5，4c-5，5b） | /Odometry・/cloud_registered がビット単位で一致 | 合格 |
| 初期位置の受け取り（2-3） | 届く時刻・パラメータ／トピックによらず RMS 1 mm 以下 | 合格 |
| 地図の水平（3b-3） | map_level2 の床・天井 0.17°・0.16° | 合格 |
| 加速度のバイアス（3b-4） | y が地図作成の終わりと 0.066 m/s² 違う（基準 0.03） | 不合格（判定保留）：平らな床では y の可観測性が低い（未確認） |
| twist の補正（3-2） | 旋回中の RMS 0.179 m/s（補正なし 0.362） | 合格 |
| 1 分離型との比較（5，5b） | xy RMS 0.017〜0.019 m，最大 0.046〜0.052 m | 合格 |
| 2 初期化（5） | yaw の差 −0.157°，LOST 0 回 | 合格 |
| 3 FAST-LIO 単体の収束範囲（5） | 0.5 m・20° までは戻る，1 m・30° 以上は発散 | 測定のみ |
| 4a 歩行中のリセット（5b） | +1.0 m・+30°，+1.5 m・+60° で 1.2〜1.9 s で戻る，重力の差 0.08〜0.41° | 合格 |
| 4a の決定性（5，5b） | 全区間 RMS 79〜260 mm（戻った後は 0.7〜1.4 mm） | **不合格**：既知の制約（下） |
| 4b 静止中のリセット（5b） | 静止区間の中で 7.1〜8.5 s にリセット，gravity_check 0.24〜0.35° | 合格（段階 5 の +0.5 m・+15° は FAST-LIO が自分で戻り不合格） |
| 5 壁を消す，7 静止中の揺れ（5） | 最大 0.018 m / 0.79°，yaw の標準偏差 0.10° | 測定のみ |
| 6 地図の一部が無い（5b） | 入る 3.1〜3.4 s 前に検知，出た後は正しい姿勢を保った（リセットでなく FAST-LIO が保った） | 合格（段階 5 の切り方は初期化が失敗し不合格：試験の設計の誤り） |
| 8 処理時間（5） | 平均 2.2〜2.4 ms（元 2.32 ms），最大 3.5 ms 以下 | 合格 |
| 9 gtest（4，5） | 全件 | 合格 |
| slam.launch.py（5b-5） | mapping は変更前と同じ，prior_map の TF の二重なし，raw_bag の launch と RMS 0.9 mm，追従が止まらない | 合格 |

**暫定値**（すべて bag 2（2026/12/02，1 か所，1 日）だけから決めた）：guidedog の `check.init_min_inlier_ratio` 0.75・`init_min_margin` 0.1・`init_max_tilt_diff_deg` 2.0，
`check.fl.*`（`min_effective_degraded` 100，`jump_translation` 0.3 m，`jump_rotation_deg` 25，`min_inlier_ratio` 0.75，`max_correction_*` 0.2 m・3°，`lost_after_failures` 3），
`reset.*`（`motion_acc_tol`・`motion_gyr_tol` 0.1，`stationary_duration` 2 s，`max_speed` 1.5 m/s），FAST-LIO の `localization.wait_motion_*_tol` 0.1．
見直しに要るデータ：別の日・別の場所（廊下の長い所，開けた所，人の多い所）の走行，静止 30 s とその場の旋回を含む較正用の走行，実機で誤って止まった・見失った場面の記録．

**次にやるべきこと**（詳細は末尾の「次にやるべきこと」）：実機の NUC での走行（誤って止まった回数，地図が無くかつ外れる場面），較正用の bag，
経路追従が /localization/status を読む改修，跳んだスキャンの TF が 1 回出る件，閾値の見直し．

**既知の制約**：歩行中のリセットは決定的でない（5b-4 の後の「既知の制約」）．stop_tf_on: degraded でも跳んだスキャンの TF が 1 回出る．
地図の無い場所では位置が正しくても TF が止まる（経路は地図の中に限る前提では正しい動きとする）．

**データとスクリプトの場所**：bag と試験用の地図は `$GUIDEDOG_DATA`（既定 `~/guidedog_data/bag/20261202/`），guidedog_localization は
guide_dog_robot（go2_mpc_ws）．スクリプトは `test/guidedog_env.sh` でワークスペースを source する．全試験のやり直しは `run_all.sh 出力dir`．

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

## 段階 1：地図の読み込みと固定（2026/12/14）

### 1-1. 実装
`src/laserMapping.cpp` だけを変えた．新しいパラメータの既定値ではどれも従来と同じ動作になる（1-4 で確かめた）．

| パラメータ | 既定 | 意味 |
|---|---|---|
| `frames.world` | `""` | 世界座標系の名前．空なら `camera_init`，`localization.enable` のときは `map` |
| `frames.body` | `"body"` | IMU の座標系の名前 |
| `localization.enable` | `false` | true で事前地図を ikd-tree に読み込んで固定する |
| `localization.prior_map_path` | `""` | 事前地図の PCD（map 座標系） |
| `localization.map_voxel` | `0.0`（段階 5 のやり直しで `-1.0` から変更） | 地図を間引く大きさ [m]．負なら `filter_size_map`（0.5），0 なら間引かない |

`localization.enable` が true のとき：
- 起動時に地図を読み込み，VoxelGrid で間引いて `ikdtree.Build` する（読めなければ FATAL を出して止まる）．
- `lasermap_fov_segment` と `map_incremental` を呼ばない（地図は変わらない）．
- `publish.map_en` と `pcd_save.pcd_save_en` を false にして WARN を出す．
- 世界座標系の名前は `map`（/Odometry，/path，/cloud_registered，TF の親）．
- 初期姿勢は今は `mapping.init_pos`・`init_rpy_deg`（map での IMU の姿勢）で与える．
  `/fast_lio/initial_pose` での受け取りと `extrinsic.base_to_imu`（段階 0 の案 A）は段階 2 で入れる．

地図のメタデータ：地図作成モードで map_save したとき，`map_file_path` の拡張子を `.yaml` に替えたファイルも書く
（frame，IMU の初期化直後の重力の向き，保存時のフィルタの重力，初期姿勢，LiDAR→IMU，日時）．
guidedog_localization の prepare_map は，入力の横に `.yaml` があれば重力の向きを `--tf` で回して map 座標系に直し，
出力の横に `.yaml` を書く（入力のメタデータは `# in:` で残す）．

試験用のスクリプト（このディレクトリ）：

| ファイル | 内容 |
|---|---|
| `make_map_meta.py` | map_save より前に作った既存の地図の `map.yaml` を，bag の静止中の加速度から作る |
| `clean_map.py` | 5 番目の近傍が √5 m より遠い点を除いた地図を別名で書く（元の地図は上書きしない）．`.yaml` も写す |
| `cmp_sep.py` | 統合型の軌跡を base_link に直し，分離型の結果と比べる |
| `run_stage1.sh` | 段階 1 の試験一式．`run_all.sh 出力dir` から呼ぶ |

### 1-2. prepare_map の `--tf` が取るもの（調べた結果）
prepare_map は入力の点（camera_init 座標系）に `--tf` の変換を掛けて map 座標系にする．つまり `--tf` は
**T_map_camera_init** で，camera_init の原点は起動時の **IMU** なので，値は **base_link→IMU**
`0.2992 0.0233 0.0545 0 15.00003507652495 0` になる（静的 TF map→camera_init と同じ値）．
guidedog の README の例 `0.3 0.0 0.1 0 15 0` は base_link→LiDAR（計算すると (0.300, 0.000, 0.100)，15°）で，
IMU とは y で 23 mm，z で 45 mm 違う．README の例と説明を base_link→IMU に直した．

### 1-3. 地図の準備（測った結果）
- 外れ値：`clean_map.py` で除いたのは (−7.29, −59.76, 3.68) の 1 点（5 番目の近傍 51.96 m）．12793 点 → 12792 点．
  出力は `bag/20261202/1/map_clean.pcd`・`map_clean.yaml`．元の `map.pcd` はそのまま．
- 既存の地図のメタデータ `bag/20261202/1/map.yaml`（`make_map_meta.py`）：bag 1 の最初 5 s（1001 サンプル）の加速度の平均を
  base_link→IMU で回したもの．map の上向きは roll −0.210°，pitch 2.287°．
  重力の向き（下向き）は [0.039913, 0.003671, −0.999196]．
- 照合：bag 1 を地図作成モードで走らせて map_save → prepare_map で作ったメタデータでは [0.039505, 0.003158, −0.999214]．
  上の値との違いは 0.038°．
  （FAST-LIO の IMU の初期化は最初の数十サンプルの平均で，上は 5 s の平均．この差だと思うが（未確認）．）

**重力（pitch 2.29°）と床の法線（約 1.9°）の 0.4° の違い**

測った結果：
- FAST-LIO の重力の推定を map 座標系で見ると，pitch は t = 0.3 s と 13.1 s で 2.26°，62 s で 1.79〜1.80°（init_pose の i3_none_t と i3_none_f の mat_pre）．
- 同じ間に，加速度のバイアスの推定は 0 から (0.027, 0.119, −0.092) と (−0.082, 0.015, −0.129) m/s² まで動いた．
- 床の法線から求めた傾き（約 1.92°）は，この 2 つの値（2.26°，1.80°）の間にある．

考察（未確認）：
- 静止中の加速度だけでは，加速度のバイアスと傾きを区別できない．0.0065 g（0.064 m/s²）の水平方向のバイアスが約 0.37° に当たり，
  上のバイアスの推定の大きさと同じくらい．メタデータの重力は「バイアスを 0 とした静止中の向き」なので，0.4° ほどの誤差はありうる．
- 床そのものが map の xy 平面に対して傾いている（地図の作り方による），床の点の当てはめの偏り，という可能性もある．
- 段階 2 の roll・pitch の検査（1° 以上ずれたら失敗）は，この 0.4° より十分大きいので，判定には影響しないと考える．

### 1-4. 既定（enable false）で従来と同じか（測った結果）
改修前（5141bc5 の laserMapping.cpp．`git stash` で戻してビルド）と改修後で，bag 1 を既定の設定・1 倍速で走らせた．
- /Odometry の 618 姿勢を書いた csv：**ビット単位で一致**（`cmp`）．
- /cloud_registered の 34410 点：一致（`np.array_equal`）．
- ログは `frames: world 'camera_init', body 'body'`．
`run_stage1.sh` で比べるときは，改修前の結果の csv を `OLD_REF=` で渡す．

### 1-5. 統合型で bag 2 を走らせた結果（測った結果）
初期姿勢は bag 2 の正しい姿勢 base_link (−1.45, −0.05, yaw −2.988 rad) に base_link→IMU を掛けた
map→IMU (−1.7421, −0.1188, 0.0545)，rpy (0, 15, −171.1998)°．地図は map_clean.pcd．1 倍速．
`pcd_save_en` と `map_en` は true を渡し，強制的に無効になるのを見た．

| map_voxel | ikd-tree の点の数 | 1 スキャンの処理時間 平均 / 最大 | 分離型との差 xy RMS / 最大 | yaw の差 最大 |
|---|---|---|---|---|
| 0.5 | 3016 | 2.19 / 2.90 ms | 0.021 / 0.049 m | 0.79° |
| 0（間引かない） | 12792 | 2.51 / 41.23 ms | 0.015 / 0.045 m | 0.47° |

- ログ：`frames: world 'map'`，`publish.map_en is forced to false`，`pcd_save.pcd_save_en is forced to false` の WARN が出た．
- `gravity check: 0.000 deg`，mount check は IMU roll −0.781°・pitch 17.008°（基準の 1° 以内）．
- 分離型との比較は，分離型（`init_pose/loc/run_loc.sh`，FAST-LIO＋guidedog_localization）の map→base_link の 455 点との差．
  これは段階 5 の試験 1 の判定ではない（段階 5 では外れ値を除いた地図で両方を走らせて比べる）．
- 492 スキャンを処理（受信 500）．最初の 7 スキャンで `No point, skip this scan!` が出た（どちらも 7 回）．
  bag 1 の地図作成モードでは 1 回だった．IMU の初期化中のスキャンだと思うが，bag 2 の地図作成モードでは数えていない（未確認）．
- `run_all.sh` でやり直した 2 回目（14:00）：統合型の /Odometry の csv は map_voxel 0.5・0 とも 1 回目と**ビット単位で一致**，
  既定（enable false）の csv も一致した．処理時間は 0.5 で 2.22 / 6.99 ms，0 で 2.44 / 3.22 ms．
  分離型との差は 0.022 / 0.049 m と 0.016 / 0.046 m（分離型の側を走らせ直したので少し変わった）．
- 1 回目の map_voxel 0 の最大 41 ms は 2 回目には出ず（3.22 ms），1 回だけの値だった．原因は調べていない（未確認）．
  段階 5 の試験 8 で処理時間を詳しく測る．

### 1-6. 段階 1 でしていないこと
- `extrinsic.base_to_imu` と静的 TF の送出（案 A）：段階 2 で初期位置の受け取りと一緒に入れる．
- 初期位置を待つ間に毎スキャン状態を戻す処理，重力の基準値の保存，/fast_lio/initial_pose：段階 2．

**追記（段階 2 の前）**：段階 1 の初期姿勢の与え方（`mapping.init_pos`・`init_rpy_deg` に map→IMU）は段階 2 で使えなくなった（地図固定モードでは起動時にエラー）．
`run_stage1.sh` は同じ姿勢を `localization.initial_pose`（roll・pitch 0）と `extrinsic.base_to_imu` で与えるように直した．上の 1-5 の数値は段階 1 のコードでの結果．

**41 ms が起きた時刻（段階 1 のログから分かる範囲）**：段階 1 では 1 スキャンごとの処理時間を残していなかった．
ログにあるのは前半・後半の平均だけで，41 ms が出た回は前半 2.61 ms・後半 2.41 ms，出なかった回は 2.45 ms・2.43 ms．
前半だけが 0.16 ms 高く，約 39 ms の余分が前半の 246 スキャンの 1 回に入った分とほぼ同じなので，前半（0〜約 25 s）に起きたと考える（未確認）．
段階 2 から `stats.scan_log_path` で 1 スキャンごとに，最初のスキャンからの秒数・処理時間・点の数（歪み補正後，間引き後）・effct_feat_num を書く．段階 5 の試験 8 で使う．

## 段階 2：初期位置の受け取り（2026/12/14）

### 2-1. 実装（FAST-LIO，`src/laserMapping.cpp`）
新しいパラメータ（既定ではどれも従来の動作を変えない．2-5 で確かめた）：

| パラメータ | 既定 | 意味 |
|---|---|---|
| `extrinsic.base_to_imu.enable` | `false` | base_link→IMU を使う（段階 0 の案 A） |
| `extrinsic.base_to_imu.xyz` / `.rpy_deg` | `[0,0,0]` | mid360.yaml に `[0.2992, 0.0233, 0.0545]` / `[0, 15.00003507652495, 0]`（enable は false）を書いた |
| `extrinsic.publish_static_tf` | `false` | 静的 TF body→base_link（base_to_imu の逆）と body→livox_frame（extrinsic_T/R）を出す |
| `frames.base` / `frames.lidar` | `base_link` / `livox_frame` | 上の静的 TF の名前 |
| `localization.initial_pose` | `[]` | map での base_link の姿勢 [x, y, z, roll, pitch, yaw(deg)]．空なら /fast_lio/initial_pose を待つ |
| `localization.wait_motion_acc_tol` | `0.1` | 待つ間，\|加速度\| が静止中の平均から相対でこれを超えたら WARN |
| `localization.wait_motion_gyr_tol` | `0.1` | 待つ間，角速度（バイアスを引く）がこれ [rad/s] を超えたら WARN |
| `localization.ref_scans` / `ref_min_effective` | `50` / `100` | effct_feat_num ≥ 100 のスキャンが 50 回続いたら重力とバイアスを基準値として保存 |
| `stats.scan_log_path` | `""` | 1 スキャンごとの記録 |

- 地図作成モードで `base_to_imu.enable` のとき，初期姿勢は base_link→IMU（world = 起動時の base_link）．`mapping.init_pos`・`init_rpy_deg` と同時に使うとエラー．
- 地図固定モード（`localization.enable`）：
  - `/fast_lio/initial_pose`（PoseWithCovarianceStamped，map での base_link）を購読する．購読は `cb_group_main_`（timer と同じ排他グループ）．
  - `/fast_lio/state`（transient local）に `IMU_INIT` → `WAITING_POSE` → `TRACKING` を出す．
  - IMU の初期化直後の状態と共分散を保存し，初期位置が来るまでは毎スキャン（`p_imu->Process` の後）その状態に戻して return する（/Odometry も TF も出さない）．このとき IMU の動きを調べて WARN．
  - 初期位置を受け取ったら次のスキャンで反映：rot = R_map_imu，pos = p_map_imu（= T_map_base·T_base_imu），vel = 0，
    grav = R_map_imu·rot0ᵀ·grav0（`gravityForNewPose`），バイアスは初期化直後のまま，共分散は初期値．
    gravity_check（初期化直後の加速度の平均との角度）と，地図のメタデータの重力との角度をログに出す．
  - 2 回目以降の初期位置（リセット）は，grav とバイアスを基準値（無ければ初期化直後の値）に戻す．段階 4 で試す．
  - 地図の横の `.yaml` から gravity_direction を読む（無ければ WARN して比べない）．
- gtest に `GravityForNewPoseKeepsAlignment` を足した（5 件すべて合格）．

### 2-2. 実装（guidedog_localization）
- `mode: fastlio_prior_map`（既定は `separate` で従来どおり）：
  - 生の `/livox/lidar` を TF（base_link→livox_frame，FAST-LIO の静的 TF）で base_link に直して重ね（0.5 m 未満は除く），既存の初期位置合わせ（全周探索，一致率と差の判定）で地図に合わせる．
  - `/livox/imu` の直近 400 個（2 s）の加速度の平均を base_link に直し，NDT の yaw のもとで地図のメタデータの重力と重なる roll・pitch を求める．
    NDT の roll・pitch との差が `check.init_max_tilt_diff_deg`（1.0°）以上なら初期化を失敗とする（WARN，送らない）．
  - 成功したら `/fast_lio/initial_pose` に送る．TF map→odom は出さない．走行中の位置合わせ（track）はしない（段階 4 で監視を入れる）．
- `launch/raw_bag_fastlio_prior_map.launch.py`：FAST-LIO（localization.enable，base_to_imu.enable，publish_static_tf）＋ guidedog（fastlio_prior_map）＋ bag．静的 TF のノードは起動しない．

### 2-3. 試験の結果（測った結果，1 倍速，bag 2，map_clean.pcd，`run_stage2.sh`）

**統合型の launch で初期化から（L1）**
- guidedog：一致率 0.93，2 位との差 0.25．roll・pitch は NDT −0.413°・3.557°，重力から −0.611°・4.290°，差 0.198°・0.733°（上限 1°）→ 送った姿勢 (−1.4544, −0.0411, 0.0013)，yaw −171.420°．
- FAST-LIO：gravity check 0.000°，地図のメタデータの重力との角度 0.773°．50 スキャン後の基準値は地図の重力と 0.759°，加速度のバイアス (0.003, 0.008, −0.007) m/s²．
- 待つ間の動きの WARN 0 回（\|加速度\| のずれの最大 0.036，角速度の最大 0.015 rad/s）．

**初期位置が届く時刻によらないこと（判定：3 通りの軌跡の差が RMS 1 mm 以下）**
WAITING_POSE（bag の開始から 1.32 s）の直後・1.025 s 後・3.000 s 後に，上の姿勢を `pose_sender.py` で送った．3 通りに共通する時刻（451 点，5.40〜50.40 s）で直後と比べた：

| 送った時刻 | 位置の差 RMS | 最大 | 回転の差 最大 | 判定 |
|---|---|---|---|---|
| 1 秒後 | 0.546 mm | 3.445 mm | 0.100° | **合格** |
| 3 秒後 | 0.854 mm | 6.492 mm | 0.095° | **合格** |

- 時間帯別に見ると，差は反映した直後に大きい：1 秒後の回は自分の最初の姿勢（3.5 s）で 10.85 mm，3 秒後の回は 5.7 s で 6.49 mm．
  0〜10 s の RMS は 2.65 mm・2.09 mm，10 s 以降は 0.31〜0.85 mm．
- 考察（未確認）：待つ間は毎スキャン状態を戻すが，ImuProcess の内部（直前の IMU，歪み補正の起点の加速度・角速度）と，反映したスキャンの IMU のノイズは時刻で違う．
  反映した直後の数スキャンはこの差が残り，その後は地図との照合で同じ解に寄る，と考える．

**パラメータとトピックで同じ結果になること（判定：RMS 1 mm 以下）**
- `localization.initial_pose`（IMU の初期化と同じスキャンで反映）と，トピックで直後に送ったもの（次のスキャンで反映）：共通 492 点で RMS 0.226 mm，最大 2.428 mm（2.5 s），回転の差 最大 0.046° → **合格**．

**待つ間の動きの WARN が bag 2 の静止区間で出ないこと**
- L1・3 通り・パラメータの 5 走行とも 0 回．待つ間の最大は \|加速度\| のずれ 0.027〜0.036，角速度 0.009〜0.015 rad/s（閾値 0.1・0.1）．
- 閾値の既定値は bag 1 の静止中の最大（0.031，0.015 rad/s）の約 3 倍として決めた．このとき同じスクリプトで bag 2 の値（0.033，0.015）も表示していた．
- 逆に，初期化を失敗させた走行（下の W_tilt05）では FAST-LIO が待ち続け，ロボットが動き出すと WARN が出た：
  最初の WARN は bag の 12.55 s（角速度が 0.1 rad/s を超えるのは受信時刻で 12.45 s）．32 回（1 s ごとに間引いて表示）．
- 訂正：段階 2 の前に「bag 2 は 14.40 s まで静止」と書いたが，これは最初の IMU のヘッダの時刻（bag の開始より 1.95 s 前）から数えた値だった．bag の開始から数えると 12.45 s．

**roll・pitch の検査が働くこと（W_tilt05）**
- `check.init_max_tilt_diff_deg` を 0.5 にすると，差 0.733° で初期化は失敗し，/fast_lio/initial_pose は送られなかった（FAST-LIO は WAITING_POSE のまま，/Odometry 0 姿勢）．

**roll・pitch を 0 として与えたとき（参考，段階 2 の最初の確認）**
- bag 2 の初期位置で base_link は map に対して pitch 約 3.6°（NDT）〜4.3°（重力から）傾いている．
  `localization.initial_pose` に roll・pitch 0 を入れると，地図の重力との角度は 4.345°，50 スキャン後も 2.816° で，加速度のバイアスが (0.271, 0.041, 0.094) m/s² まで動いた．
  NDT の roll・pitch を使った L1 では 0.773° と (0.003, 0.008, −0.007)．試験 2 などで初期位置を (x, y, yaw) だけで与えるときは，roll・pitch を NDT から取る必要がある．

### 2-4. 統合型の重力と地図の重力の 0.77°（考察，未確認）
NDT の pitch（3.56°）と重力から求めた pitch（4.29°）の差 0.73° とほぼ同じ．1-3 の 0.4°（静止中の加速度だけではバイアスと傾きを区別できない）と同じ種類の誤差が，
地図を作った bag 1 と今の bag 2 の両方に入るので，0.4° の 2 倍程度までは起こりうると考える．上限 1° に対して余裕は 0.27° しかない．別の場所・別の日の bag で確かめる必要がある．

### 2-5. 既定値で従来と同じか（測った結果）
- FAST-LIO 既定（enable false），bag 1，1 倍速：/Odometry 618 姿勢は 5141bc5 の結果とビット単位で一致，/cloud_registered 34410 点も一致．
- guidedog の分離型（mode 既定）：`init_pose/loc/run_loc.sh`，bag 2：初期化 −171.3°・一致率 0.94・差 0.24，LOST 0 回（段階 1 の前と同じ）．

## 段階 3 の前：地図を重力で水平にする（2026/12/14）

### 3-0-1. 実装
- `level_map.py 入力.pcd 出力.pcd`：入力の `.yaml` の gravity_direction を −z に重ねる最小の回転（回転軸は水平）で，原点のまわりに地図を回す．
  出力の `.yaml` は gravity_direction (0, 0, −1)，掛けた回転，入力のメタデータ．元の地図は残す．
  map_clean → `bag/20261202/1/map_level.pcd`・`.yaml`：回転 2.297°，x 軸の向き（yaw）の変化 −0.004°．**以降の段階と試験は map_level を使う．**
- FAST-LIO `pcd_save.level_with_gravity`（既定 false）：map_save で，IMU の初期化直後の重力を −z に重ねる同じ回転（`levelingRotation`）を掛けて保存し，
  `.yaml` に回転（leveling_R）と水平にする前の重力を書く．地図作成モードで `extrinsic.base_to_imu.enable` と一緒に使うと
  world = 起動時の base_link を水平にしたものになり，prepare_map の `--tf` は `0 0 0 0 0 0` でよい（`run_map.sh` は `PREP_TF=` で替えられる）．
- FAST-LIO `localization.tilt_from_imu`（既定 false）：最初の初期位置の roll・pitch を使わず，IMU の初期化中の加速度の平均と地図の重力
  （メタデータ．無ければ −z）から決める（`rollPitchFromGravity`）．位置と yaw は受け取った値．リセットでは受け取った roll・pitch を使う．
- guidedog の `check.init_max_tilt_diff_deg` の既定を 2° にした（暫定．根拠は params.yaml のコメント）．
- gtest に `LevelingRotationKeepsYaw` と `RollPitchFromGravityOnLevelMap` を足した（7 件すべて合格）．
- `clean_map.py` を import したときに本体が動き，map_level.pcd を写しで上書きしていたのを直した（`__main__` の判定．元の地図は読むだけで無事）．

### 3-0-2. 床と天井の法線（測った結果．判定：z 軸から 0.3° 以内）
`plane_normals.py`（z の分布の山の付近の点に平面を当てはめ，平面から 0.15 m 以内の点を選び直して 5 回くり返す）：

| 地図 | 床 | 天井 | 判定 |
|---|---|---|---|
| map_clean | 1.945°（x 方向 +1.944°） | 1.924° | — |
| map_level（重力で水平） | 0.374°（x −0.345°，y +0.145°） | 0.394°（x −0.365°，y +0.148°） | **不合格** |
| 地図作成モードで水平にした地図（ML，bag 1 を今のコードで） | 0.155° | 0.171° | 合格 |

- 最初は z の帯（±0.15 m）だけで点を選んでいて，傾いた地図では床の一部しか入らず map_clean で床 0.916°・天井 1.847° と食い違った．平面で選び直すようにして上の値になった．
- 考察（未確認）：map_level の床と天井は同じ向き（x −0.35°，y +0.15°）に傾いているので，建物の平面どうしは合っていて，
  地図の重力（bag 1 の最初 5 s の加速度の平均）が床・天井と 0.37〜0.39° 食い違っている．1-3 の 0.4°（静止中は加速度のバイアスと傾きを区別できない）と同じ大きさ．
  ML（同じ bag 1．重力は FAST-LIO の初期化の平均で，map.yaml と 0.038° 違う）では 0.16° なので，地図の点（既存の map.pcd は今と違う設定の走行から作った）の違いも入っている．

### 3-0-3. map_level で統合型を走らせた結果（測った結果，bag 2，L_level）
| | map_clean（段階 2 の L1） | map_level |
|---|---|---|
| NDT の roll・pitch | −0.413°，3.557° | −0.533°，1.275° |
| 重力から求めた roll・pitch | −0.611°，4.290° | −0.727°，2.009° |
| 差（roll / pitch） | 0.198° / 0.733° | 0.195° / 0.735° |
| 初期位置の反映時の地図の重力との角度 | 0.773° | 0.773° |
| 50 スキャン後の重力と地図の重力の差 | 0.759° | 0.729° |
| 加速度のバイアス | (0.003, 0.008, −0.007) | (0.008, 0.005, −0.007) |

- 地図を水平にすると roll・pitch はどちらも約 2.3° 小さくなったが，差は変わらなかった．地図を剛体として回しただけなので，NDT の解も重力から求めた値も同じだけ動く．
- 段階 3 のコードの変更（twist・共分散）は推定に関わらないので，L1 と比べてよいと考える．
- 2 位は「位置 (−1.39, −0.66) 向き −175.7°，一致率 0.70，1 位との差 0.62 m・4.4°」になった（map_clean では 97.1° の解）．0.5 m 以上離れているので別の解．差は 0.23．

### 3-0-4. (x, y, yaw) だけで与え roll・pitch を加速度計から決める（判定：map_level で加速度のバイアス 0.05 m/s² 未満，重力の差 1° 未満）
`pose_sender.py` で roll・pitch 0 の姿勢を送った（FAST-LIO 単体，1 倍速）．

| 走行 | roll・pitch | 50 スキャン後の重力と地図の重力の差 | 加速度のバイアス [m/s²] | 判定 |
|---|---|---|---|---|
| TI_level（map_level，tilt_from_imu） | 加速度計から −0.747°，2.009° | 0.357° | (−0.064, −0.017, −0.016)，大きさ 0.068 | **不合格**（バイアス） |
| Z_level（map_level，0 のまま） | 0，0 | 1.448° | (0.115, 0.049, 0.041) | 参考 |
| TI_clean（map_clean，tilt_from_imu） | 加速度計から −0.614°，4.303° | 0.379° | (−0.068, −0.012, −0.017) | 参考 |
| L_level（map_level，NDT の roll・pitch） | −0.533°，1.275° | 0.729° | (0.008, 0.005, −0.007) | 参考 |

- 重力の差は合格（0.357°），バイアスが 0.068 m/s²（x が −0.064）で基準を満たさない．
- 考察（未確認）：0.064 m/s² は傾き 0.37° に当たり，map_level の床・天井の傾き（0.37〜0.39°）と同じ大きさ．
  加速度計から決めた姿勢は地図の重力に合うが，地図の形（床・天井）とは 0.37° 違う．照合で姿勢が形のほうに引かれ，
  重力（S2）はゆっくりしか動かないので，その差を加速度のバイアスが受け持った，と考える．
  NDT の roll・pitch（地図の形に合わせたもの）を使う L_level ではバイアスが小さいのも，これと合う．
- 参考の実験（スクラッチ，既定には使わない）：map_level を床と天井の法線の平均でさらに 0.384° 回して水平にした地図で TI と同じことをすると，
  重力の差 0.160°，バイアス (−0.030, −0.007, −0.006) で，どちらの基準も満たした．
  地図を「重力」でなく「床・天井」で水平にするか，地図の重力を走行後のバイアスの推定で直すと，この方式が使える可能性がある（未確認．決めるのは利用者）．

### 3-0-5. 地図作成モードで水平にした地図（ML，bag 1，base_to_imu.enable，level_with_gravity）
- `.yaml`：gravity_direction (0, 0, −1)，leveling_rotation 2.271°，水平にする前の重力 (0.039505, 0.003158, −0.999214)．prepare_map（`--tf 0 0 0 0 0 0`）の出力も (0, 0, −1)．
- 床 0.155°，天井 0.171°（上の表）．
- map_level との最近傍の距離の中央値は 0.10 m で，ICP で合わせると並進 (0.055, −0.007, 0.054) m，pitch 0.26°．
  以前 extrinsic_est_en false で作った地図（verify2 の M_f_map）に同じ水平化の回転を掛けたものとは中央値 0.06 m．
  既存の map.pcd は今と違う設定の走行から作られていて，その違いが入っていると考える（未確認）．
  初期姿勢の与え方（camera_init ＋ `--tf` と base_to_imu）で最大 127 mm 違うことは init_pose の README に記録がある．

## 段階 3：出力（2026/12/14）

### 3-1. 実装
FAST-LIO：
- `publish_odometry`：**共分散を書き込んでから送る**ようにした（以前は送った後に書き込んでいて，1 スキャン遅れ，最初は 0）．
  並びを状態に合わせた（pos 0〜2，rot 3〜5．以前は入れ替わっていた）．回転の誤差は機体座標系の右からの摂動（`SO3::boxplus` が x·Exp(δ)）なので
  R·Σ·Rᵀ で world の軸に直した．位置と回転の相関の分も同じく直した．
- twist（child_frame_id = body の軸）：linear = Rᵀ·v_imu + ω×r，angular = ω．r は base_link の原点の IMU 座標系での位置
  （`extrinsic.base_to_imu` が有効なとき (−0.2749, −0.0233, −0.1301)．無効なら 0 で IMU の速度）．ω はそのスキャンの IMU の角速度の平均 − bg．
  twist の共分散：linear は Rᵀ·P_vv·R，angular はジャイロのバイアスの分散（下限の目安）．
- `/fast_lio/health`（`fast_lio/msg/Health`）：effct_feat_num，res_mean_last，points_down，speed，proc_ms．毎スキャン．
guidedog_localization（fastlio_prior_map）：
- `/Odometry`（map → body）を静的 TF body → base_link で直して `localization/odom` に出す．形は従来と同じ（frame map，child base_link）．
  補正と平滑化はしない．twist は FAST-LIO の値の軸を base_link に回したもの．twist の共分散も回す．

### 3-2. twist の確認（判定：|yaw の角速度| ≥ 0.3 rad/s の区間で補正ありの RMS < 補正なしの RMS）
`twist_check.py`：/localization/odom の姿勢の中心差分（±1 スキャン，間隔 0.2 s）から base_link の軸での速度を求め，
(a) FAST-LIO の twist（補正あり）と (b) 補正なし（/Odometry の linear から ω×r を引いて base_link の軸に回したもの）と比べた．bag 2，map_level．

| ω の取り方 | 区間 | 補正あり | 補正なし | 判定 |
|---|---|---|---|---|
| 最後の IMU 1 個（最初の実装） | \|yaw の角速度\| ≥ 0.3（93 標本） | 0.262 m/s | 0.362 m/s | 合格 |
| 〃 | 全区間（461 標本） | 0.229 m/s | 0.191 m/s | （補正ありが悪い） |
| **スキャンの IMU の平均（今の実装）** | \|yaw の角速度\| ≥ 0.3（93 標本） | **0.179 m/s** | 0.362 m/s | **合格** |
| 〃 | 全区間（456 標本） | 0.129 m/s | 0.192 m/s | |

- 最初の実装では |ω×r| が最大 1.53 m/s（yaw の角速度は最大 1.84 rad/s，|r| は約 0.30 m なので 0.55 m/s 程度のはず）で，
  全区間では補正ありのほうが悪かった．最後の IMU 1 個には歩行の振動がそのまま入るためと考え（未確認），スキャンの平均に変えた．
  変えた後の |ω×r| の最大は 0.576 m/s．判定の基準は変えていない．
- 残る差（0.13〜0.18 m/s）は，中心差分が 0.2 s の平均であるのに対し twist はスキャンの終わりの瞬間の値で，
  歩行の揺れの分が違うためと考える（未確認）．

### 3-3. 共分散の値（/Odometry，bag 2，map_level，測った結果）
| 時刻（推定開始から） | 位置の分散 [m²]（x, y, z） | 回転の分散 [rad²]（x, y, z） | σ（位置，回転） | 速度の分散 [m²/s²] |
|---|---|---|---|---|
| 0.0 s | 1.9e-5，1.7e-5，2.9e-6 | 4.3e-7，2.2e-7，2.4e-6 | 0.43 cm，0.088° | 1，1，1 |
| 0.1 s | 1.7e-5，1.6e-5，3.0e-6 | 4.2e-7，2.7e-7，2.0e-6 | 0.41 cm，0.081° | 3.3e-3，3.2e-3，8.0e-4 |
| 22.9 s | 7.3e-6，7.8e-6，1.8e-6 | 1.1e-7，2.9e-7，6.9e-7 | 0.28 cm，0.048° | 1.7e-4，1.6e-4，1.0e-4 |
| 45.7 s | 8.2e-6，8.0e-6，1.7e-6 | 4.6e-7，2.2e-7，2.0e-6 | 0.29 cm，0.081° | 1.6e-4，1.6e-4，9.6e-5 |

- 位置は m² で 1e-6〜1e-5（σ 数 mm），回転は rad² で 1e-7〜1e-6（σ 0.05〜0.09°）．単位に合った大きさで，位置が回転より桁違いに大きいことはない．
- 0.0 s（初期位置を反映した直後のスキャン）の速度の分散 1 は，初期値（単位行列）が 1 回の照合ではまだ縮まないため．次のスキャンで 3e-3．
- 以前の並びでは位置の欄に回転の分散（1e-7 程度）が入っていた．

### 3-4. /fast_lio/health（bag 2，map_level）
458 件．effct_feat_num 中央値 482（最小 202），res_mean_last 中央値 0.026 m，points_down 中央値 670，speed 最大 1.31 m/s，proc_ms 平均 2.24・最大 2.94．

### 3-5. 既定値で従来と同じか（測った結果）
- FAST-LIO 既定（enable false），bag 1：/Odometry の姿勢 618 件は 5141bc5 とビット単位で一致，/cloud_registered 34410 点も一致．
  ただし /Odometry の**共分散と twist の欄の中身は変わった**（直したため．以前は共分散が 1 スキャン遅れで並びが違い，twist は 0）．
- guidedog の分離型：初期化 −171.3°・一致率 0.94・差 0.24，LOST 0 回（変わらず）．

## 段階 3 の後の確認（2026/12/14）

### 3b-1. 判定基準の訂正（加速度のバイアス）
- 3-0-4 の「加速度のバイアスの大きさ 0.05 m/s² 未満」は**取り下げた**（指示による）．加速度計には本物のバイアスがあり，0.06 m/s² 程度は十分ありうるので，
  この基準では重力の扱いの一貫性を測れない．結果を見て緩めたのではなく，基準が測りたいものを測れていなかったため．
- 代わりの基準：**自己位置推定で推定した加速度のバイアスと，地図作成の走行の終わりに推定した加速度のバイアスの差が各軸 0.03 m/s² 以内**．
- 比べる値は自己位置推定の**走行の終わり**の値にした（TI_level2 を走らせる前に決めた．`bias_check.py`）．
  理由：バイアスは数十秒かけて動く（bag 1 の地図作成で z は 0〜10 s の平均 −0.012，31〜46 s で −0.136 m/s²）ので，地図作成の終わりと同じ条件にそろえる．
  50 スキャン後の基準値も参考に出す．

### 3b-2. 地図の水平化を走行の終わりの grav で行う（map_level2）
**走行の終わりの grav（測った結果）**：bag 1 を地図作成モード（既定，1 倍速）で走らせた mat_pre（毎スキャン，照合の前の状態）．
- 終わり（t = 62.0 s）：grav（camera_init）(0.289095, 0.002831, −0.957296)，ba (−0.0820, 0.0147, −0.1286) m/s²，bg (0.01566, −0.00524, 0.00104)．
- 収束：終わりの向きからの角度は 0〜10 s で最大 0.569°，10〜20 s 0.480°，20〜31 s 0.295°，31〜46 s 0.227°，46〜62 s 0.166°，最後の 10 s 0.039°．
  後半（31 s〜）の最初と終わりの差は 0.129°．終わりに近づくほど小さくなるが，後半でもまだ 0.1° 程度動いている．
- map 座標系では (0.031477, 0.002831, −0.999500)（傾き 1.81°）．静止中の加速度から求めた map.yaml の重力と 0.486° 違う．

**map_level2**（`level_map.py --gravity ... --ba ...`）：map_clean を回転 1.811°（yaw の変化 −0.003°）．`.yaml` に gravity_before_leveling と
accel_bias_mapping_end（地図作成の終わりの ba）を書いた．map_level は残した．**以降の段階と試験は map_level2 を使う．**

**FAST-LIO の保存時の水平化**（`pcd_save.level_with_gravity`）も，保存する時点（走行の終わり）のフィルタの grav を使うように変えた．
`.yaml` には gravity_direction（水平にしたので (0, 0, −1)），gravity_direction_init（初期化直後の重力，水平にした座標系），
accel_bias_mapping_end，gyro_bias_mapping_end，gravity_source を書く．

### 3b-3. 床と天井の法線（判定：z 軸から 0.3° 以内）
| 地図 | 水平にした重力 | 床 | 天井 | 判定 |
|---|---|---|---|---|
| map_level | 静止中の加速度 | 0.374° | 0.394° | 不合格（3-0-2） |
| **map_level2** | 地図作成の終わりの grav | **0.169°**（x +0.139，y +0.097） | **0.156°**（x +0.119，y +0.100） | **合格** |
| ML（保存時に水平化．今のコード，bag 1，base_to_imu） | 保存時の grav | 0.099° | 0.103° | 合格 |
| ML（3-0-5．初期化直後の重力で水平化していたとき） | 初期化直後の重力 | 0.155° | 0.171° | 合格 |

- 走行の終わりの grav から求めた水平と床・天井から求めた水平の差（判定なし）：map_level2 で 0.16°（床 0.169°，天井 0.156°）．
  静止中の加速度から求めた水平では 0.37〜0.39° だった．grav と床・天井が 0.16° 程度でそろったので，両方の裏付けになると考える．
- ML の 0.10° は map_level2 の 0.16° より小さい．ML は今のコードの走行の点で作った地図，map_level2 は既存の map.pcd（今と違う設定の走行）の点で作った地図で，
  地図の点も違う（下の 3b-5）．

### 3b-4. map_level2 での初期化（判定：バイアスの差が各軸 0.03 m/s² 以内，50 スキャン後の重力の差 1° 未満）
地図作成の終わりの ba = (−0.0820, 0.0147, −0.1286)．bag 2，1 倍速．

| 走行 | roll・pitch | 50 スキャン後の重力の差 | 走行の終わりの ba | 地図作成の終わりとの差 | 判定 |
|---|---|---|---|---|---|
| **TI_level2**（tilt_from_imu，(x, y, yaw) だけ） | 加速度計から −0.747°，2.009° | **0.134°**（合格） | (−0.0708, −0.0509, −0.1275) | (0.011, **−0.066**, 0.001) | **不合格（判定保留）**（y） |
| L_level2（統合型，NDT の roll・pitch） | NDT −0.499°，1.754°（重力からとの差 0.246° / 0.243°） | 0.305° | (−0.0700, −0.0509, −0.1304) | (0.012, −0.066, −0.002) | 参考（同じく y が外れる） |

- 重力の差は合格．バイアスは x と z が 0.012 以内でよく合うが，**y が 0.066 m/s² 違い不合格**．
- **判定は「不合格（判定保留）」とする**（基準は変えない．利用者の判断，2026/12/14）．考察：平らな床を yaw だけで向きを変えて歩く動きでは加速度のバイアスの可観測性が低く，
  bag 1 の終わりでも grav が 0.1° ほど動いていた．bag 2 は約 43 s と短く，ba が収束していない可能性がある．roll にして 0.38° 相当で，
  姿勢は LiDAR の照合で決まるため，自己位置推定への影響は小さいと見ている（未確認）．別の日の bag で再評価する（下の「次にやるべきこと」）．
- y の差は，roll・pitch の決め方によらない：NDT の roll・pitch で始めた L_level2 も走行の終わりの ba はほぼ同じ (−0.070, −0.051, −0.130)．
  どちらも y は 0〜15 s で +0.009〜−0.016，15〜30 s で −0.057〜−0.066 に動き，その後 −0.050 前後．
- 考察（未確認）：重力の扱い（初期化の roll・pitch）の不一致なら初期化の方式で結果が変わるはずだが，変わらなかった．
  bag 2 の走行（bag 1 と逆向き，横方向の動き）で y のバイアスの推定が bag 1 と違う値に収束した，あるいは本当にバイアスが変わった（同じ日の 3 分後の走行）と考える．
  0.066 m/s² は roll 0.38° に当たる．どちらなのかは，別の bag（同じ向き・別の日）がないと区別できない．
- 50 スキャン後の基準値の ba は，走行の終わりの値とまだ大きく違う（TI_level2 で (−0.019, −0.018, −0.003)，L_level2 で (0.005, 0.010, −0.007)）．
  50 スキャン（約 5 s，静止区間の中）ではバイアスは収束していない．段階 4 のリセットでこの基準値に戻すと，その時点の推定より悪くなりうる．
- map_level2 での統合型（L_level2）は，roll・pitch の検査の差が 0.246° / 0.243°（map_level では 0.195° / 0.735°），
  50 スキャン後の重力の差が 0.305°（同じく 0.729°）で，pitch の食い違いが小さくなった．

### 3b-5. 地図どうしの比較（点と面の距離）
`map_compare.py`：B の点ごとに A の近傍（半径 0.5 m の最大 10 点，5 点以上）に面を当てはめ，その面までの距離．両方向の中央値．

| A | B | 点と面の距離 中央値 | 参考：最近傍の距離 中央値 |
|---|---|---|---|
| map_clean | map_clean（同じ地図．基準） | 1.59 / 1.59 cm | 0.0 cm |
| map_level | map_level2 | 2.68 / 2.75 cm | 3.2 cm |
| map_level | ML（3-0-5，初期化直後の重力で水平化） | 5.14 / 5.06 cm | 10.4 cm |
| map_level | ML（今のコード，終わりの grav で水平化） | 5.33 / 5.05 cm | 10.8 cm |
| map_level2 | ML（今のコード） | 4.79 / 4.89 cm | 10.2 cm |

- 同じ地図どうしでも 1.6 cm になる（近傍の点で当てはめた面のばらつき）．
- map_level と ML の差は点と面の距離で約 5 cm（最近傍の距離の 10 cm の半分）．ICP で合わせると並進 (0.055, −0.007, 0.054) m，pitch 0.26°（3-0-5）なので，
  主に位置のずれだと考える（未確認）．init_pose の README の「初期姿勢の与え方（camera_init ＋ 静的 TF と base_to_imu）で軌跡が RMS 48 mm，最大 127 mm 違う」と同じ大きさ．

### 3b-6. /Odometry の twist と共分散を読んでいるノード（調べた結果）
FAST-LIO，guidedog_localization，guide_dog_robot（/home/hurolab/go2_mpc_ws/src/guide_dog_robot，main）を grep した．
- guide_dog_robot：/Odometry を購読するノードは無い（`guidedog_bringup/config/rosbag_record.yaml` で記録するだけ）．
  `base_odom_node` は TF（map → base_link）から /odom_base を作り，速度は姿勢の差分（/Odometry を読まない）．
  `go2_trajectory_tracker` は /odom_base の姿勢（x，y，yaw）だけを読む（twist と共分散は読まない）．/localization/odom を読むノードも無い．
- guidedog_localization：
  - 統合型（fastlio_prior_map）：段階 3 で直したとおり使う．
  - **分離型（既定）**：`odomCallback` が `out = *msg` で /Odometry を写してから姿勢を書き換えるので，**pose.covariance は /Odometry の値（camera_init の軸，body）がそのまま /localization/odom（map，base_link）に入る**．
    以前は 1 スキャン遅れで並びも違う値，今は正しい並びの値だが，どちらも map・base_link には直していない．/localization/odom の共分散を読むノードは無いので，今は影響なし．
    twist は既定（`twist_from_pose: true`）で姿勢の差分に置き換えるので影響なし．`twist_from_pose: false` にすると，FAST-LIO の twist（body の軸，今は base_link の原点の速度）がそのまま入る．
  - `test/e2e_test.py` は /Odometry を自分で出して /localization/odom の姿勢を見るだけ（twist と共分散は使わない）．
- FAST-LIO：/Odometry を出すだけで，ほかに読むところは無い．

### 3b-7. run_stage3.sh を通しで走らせた結果
終了コード 0．数値は個別に走らせたときと同じ（決定的な部分は一致）．統合型の launch（NDT を通す）の roll・pitch の差は 0.215° / 0.731°（個別のとき 0.195° / 0.735°），
twist の判定は合格（0.179 / 0.362 m/s），TI_level・Z_level・TI_clean は同じ値．ML（今のコードで終わりの grav で水平化）は床 0.099°・天井 0.103°．
`run_stage3b.sh`（3b-2〜3b-5 の一式）も通しで走らせて終了コード 0．走行の終わりの grav と ba は上と同じ値（決定的），map_level2 の法線と TI_level2 の結果も同じ，
L_level2（NDT を通す）は差 0.245° / 0.245° で同じ判定．

## 段階 4：監視とリセット（2026/12/14）

### 4-1. 設計：リセットで使う重力とバイアス，控えをどちらが持つか
利用者の判断（2026/12/14）：リセットでは 50 スキャン後の基準値（ref_*）を使わない．重力は地図の値，バイアスは「最後に正常だったときの値」．

- **控えは FAST-LIO が持つ**．理由：ba・bg は FAST-LIO の状態の中にあり，guidedog から読むには毎スキャンの値を外に出す必要がある．
  控えを取る時刻（スキャンの lidar_end_time）も FAST-LIO の中で決まる．FAST-LIO は guidedog の `/localization/status`（std_msgs/String）を購読するだけでよい．
- FAST-LIO（`include/reset_state.h`，`src/laserMapping.cpp`）：
  - status が OK の間，`localization.reset.snapshot_interval`（1 s）ごとに (lidar_end_time, bg, ba) を取り，最新から `snapshot_window`（30 s）分を持つ．
  - status が OK から外れた最初の時刻 t_bad を，そのとき直前に処理したスキャンの lidar_end_time で覚える（OK に戻ったら忘れる）．
    status は 5 Hz なので，実際に悪くなった時刻より最大 0.2 s ほど後になる（＋検査の遅れ）．
  - リセット（2 回目以降の `/fast_lio/initial_pose`）：
    - 重力 = 地図の `.yaml` の gravity_direction × G_m_s2（S2 の大きさ 9.809 に正規化される）．map_level2 ならほぼ真下．メタデータが無ければ今の値のまま（WARN）．
    - バイアス = t_bad − `snapshot_lookback`（5 s）以前で最も新しい控え．t_bad が無い（OK のまま手動で送った）ときは「今 − 5 s」で探す．
      控えが無い（起動してすぐ LOST など）ときは IMU の初期化直後の値．
    - vel = 0，共分散 = 初期値（IMU の初期化直後），IMU の初期化はやり直さない．
    - ログ：重力をどれだけ変えたか，使った控えの時刻，bg・ba の前後，gravity check（初期化のときの加速度と，このスキャンの加速度の平均の 2 つ）．
  - ref_*（50 スキャン後の値）は記録用に残す（ログに出すだけ）．
  - `localization.stop_tf_when_lost`（既定 false）：status が LOST の間 TF map→body を送らない．/Odometry は送り続ける．
- guidedog（`mode: fastlio_prior_map`）：status の判定と，LOST のときの位置合わせ・`/fast_lio/initial_pose` の送信．
  判定と閾値は guidedog の README と `config/params.yaml` の `check.fl.*`（値と根拠）．
- gtest `test/test_reset_state.cpp`（段階 5 の試験 9 の元）：控えの取り方と選び方，地図の重力と控えへの置き換え，
  破綻した状態（重力 5° 傾き，ba が (0.3, −0.2, 0.1) 外れた）から FAST-LIO の ESKF の予測（get_f）で静止中の 1 s を進めたときの位置のずれ．

### 4-2. 閾値の根拠（bag 2，map_level2，外乱なし，測った結果）
`run_stage4.sh` の 2（外乱なし）：NDT の検査 47 回で一致率 0.898〜0.971，補正 最大 0.040 m / 0.35°，拘束の弱い方向 0，処理 最大 5 ms．
localization/odom の 1 スキャンごとの変化 最大 0.133 m / 11.74°（その場の旋回．最初に置いた 15° では余裕が 3.3° しかなかった），effct_feat_num 最小 204．
status は起動直後に 0.2 s DEGRADED（初期化の跳び）の後，終わりまで OK．LOST 0 回．
閾値（すべて暫定．guidedog の params.yaml）：effct_feat_num の DEGRADED 100（最小の約半分），LOST 30 が 1 s；跳び 0.3 m・25°（最大の約 2 倍）；
検査の一致率 0.75（最小 0.898．初期化の誤った解は最大 0.73），補正 0.2 m・3°（最大の 5 倍・約 9 倍）；検査に 3 回続けて失敗で LOST．

### 4-3. 試験の途中で直したこと（測った結果）
1. **最後に OK だった姿勢に，誤った姿勢そのものが入っていた**（不具合）．status は 5 Hz で決めるので，跳んだスキャンの時点ではまだ OK だった．
   → 跳んだスキャンと，その後 degraded_hold（2 s）の間は「最後に OK だった姿勢」を更新しないようにした．
2. **リセットの位置合わせが通らなかった**：生のスキャン 5 つを FAST-LIO の姿勢の差でそろえて重ねていたが，FAST-LIO が発散している（1 スキャンで 0.3〜0.47 m 動く）
   ので点群がぼやけ，一致率 0.47〜0.65 で失敗し続けた．また，ロボットは約 1 m/s で歩いており（中央値 0.73，最大 1.33 m/s），最初のやり直しの時点で
   最後に OK だった姿勢から 3.75 m 離れていて，±1 m の探索に入らなかった．
   → スキャンは 1 つにし，探す中心を「今の FAST-LIO の姿勢」→「最後に OK だった姿勢」の順にした（後者は元の仕様）．
3. **送る姿勢が古かった**：探索に 0.7〜1.8 s かかり，その間の動きを FAST-LIO の姿勢の差で補うと，発散した FAST-LIO の動きを足して 1.3 m 外れた（1 回）．
   → 探索の後に届いたスキャンを古い順に局所的な NDT で合わせて（1 回 0.1 s 分の動き），最新のスキャンの姿勢にしてから送るようにした．
4. 補正の可否を判断するときに，位置合わせに使ったスキャンではなく最新のスキャンの時刻を使っていた（不具合）→ 直した．

### 4-4. 試験の結果（測った結果，`run_stage4.sh`）
2026/12/14 に `run_stage4.sh` を通しで走らせた（終了コード 0）．

| 試験 | 結果 |
|---|---|
| gtest test_reset_state | 4 件合格．静止中の 1 s の位置のずれ：真の値 0.0000 m，地図の重力と控えに置き換え 0.0000 m，今の grav と ba のまま **0.481 m** |
| gtest test_gravity_init | 7 件合格 |
| 外乱あり ×3（20.03 s に +0.5 m・+15° を `/fast_lio/initial_pose` へ） | 3 回とも：DEGRADED 20.20〜20.35 s（跳びで検知），LOST 23.10〜23.27 s（検査に 3 回続けて失敗），リセットを送ったのは 24.30〜24.32 s，OK 26.47〜26.52 s |
| 同（外乱なしの走行と同じ stamp で比較） | 外乱の前は 0.0000 m で一致．**外乱から 4.40 s（24.43 s）で 0.1 m・2° 以内に戻り，以降ずっと保った**（3 回とも）．最後の 10 s は 0.0093 m / 0.089° |
| リセットの値（2 回目，guidedog から） | 重力：地図の値に替え 2.442° 動いた．バイアス：t_bad（20.13 s）− 5 s 以前の控え（14.63 s 時点）．ba (0.465, 0.165, −0.124) → (0.006, 0.005, −0.005) |
| リセットの位置合わせ | 今の FAST-LIO の姿勢のまわりで一致率 0.94（2 位との差 0.22），693〜699 ms．その後 7 スキャン（0.7 s 分）を順に合わせて送った．やり直し 0 回（3 回とも） |
| stop_tf_when_lost:=true（base_odom_node＋go2_trajectory_tracker，pose_timeout 0.5 s） | TF map→body の stamp が 23.131 → 26.432 s の **3.30 s 途切れた**．/odom_base も最後 23.148 s，再開 26.449 s．追従は ~/start 19.02 s，**「pose lost」約 23.68 s（TF の最後から 0.55 s）で stopRobot（Move(0,0,0) と StopMove を送り ABORTED）**．TF が戻っても再開しない（~/start が要る） |
| 既定値（FAST-LIO enable false，bag 1） | /Odometry 618 姿勢と /cloud_registered 34410 点は 5141bc5 と**ビット単位で一致** |
| 既定値（guidedog 分離型） | 初期化 −171.3°，一致率 0.94，差 0.24，LOST 0 回（この前の単独の走行は −171.1°・0.23．走らせるたびにこの程度ぶれる） |

- 追従の要求は `/stage4_test/sport_request` に出した（ROS_LOCALHOST_ONLY=1，ドメイン 79）．base_odom_node は guide_dog_robot のソースを scratch にビルドしたもの（元のリポジトリは変えていない）．
- 外乱で FAST-LIO の姿勢が跳んだ直後，/odom_base の速度は **最大 6.66 m/s** になった（base_odom_node は TF の差分で速度を出す．localization/odom の twist は 0.5 s 0 にしている）．
- リセットのときの gravity check：初期化のときの加速度と比べて 4.441°（外乱）・1.028°，このスキャンの加速度の平均と比べて 3.133°・9.030°．

### 4-5. 考察（未確認）
- **段階 5 の試験 4 の基準「gravity_check 1° 以下」は，歩いている途中のリセットでは今の比べ方で満たせない見込み**．加速度計は歩行の加速度を含み（|acc| 1.15〜1.23 g），
  初期化のときの加速度は姿勢が違う．リセットの重力は地図の値なので，重力そのものはずれていないと考える．試験 4 で何と比べるか（静止中に送る，地図の重力との角度にする，など）は利用者の判断が要る．
- 検知に約 3 s かかる（1 Hz の検査に 3 回続けて失敗）．その間の DEGRADED は TF を止めないので，追従は誤った姿勢（最大 2.3 m ずれ）で 3 s 動き続ける．
  DEGRADED で止めるか，検査を速くするかは，経路追従が /localization/status を読む改修（次にやるべきこと）と一緒に決めたい．
- base_odom_node の速度は姿勢の跳びで大きくなる（6.66 m/s）．追従ノードは pose だけ使うので今は影響しないが，速度を読むノードを足すときは注意．
- 今回の外乱は「FAST-LIO の追従は続くがずれる」種類で，今の FAST-LIO の姿勢のまわりで見つかった．FAST-LIO が大きく発散した場合は，最後に OK だった姿勢のまわりを探すが，
  歩行中は数 s で ±1 m を出るので見つからない可能性が高い（試していない）．試験 5（壁を消す）・6（地図を半分に切る）で確かめる．
- 1 種類の外乱，1 つの bag での結果．閾値はすべて暫定．

## 段階 4 の後の変更（2026/12/14，利用者の判断）

### 4c-1. リセットは静止を確かめてから（guidedog `reset.*`）
- `reset.require_stationary`（既定 true）：LOST になったら，IMU が静止を示すまで待ってからリセットする．待つ間の status は LOST のまま．
  - 静止の判定：段階 2 の FAST-LIO の動きの検出と同じ閾値（| |acc| / g − 1 | ≤ 0.1，|ω| ≤ 0.1 rad/s）．g は初期化のときの静止中の |acc| の平均．
    ω はバイアスを引かない（guidedog はバイアスを知らない．bag 2 で |bg| 約 0.017 rad/s）．
  - 静止が `reset.stationary_duration`（2 s．初期化で重ねる 20 スキャン分）続いたら，その間の生の /livox/lidar（base_link）を最大 20 個重ねて合わせる．
    FAST-LIO の姿勢は使わない．初期化と同じく roll・pitch を静止中の加速度と地図の重力で確かめる（checkTilt）．
  - LOST から `reset.stationary_wait_timeout`（10 s）たっても静止しなければ WARN を出し，リセットせずに待ち続ける．
- `reset.require_stationary: false` は試験用：段階 4 の歩行中のリセット（最新のスキャン 1 つ＋その後のスキャンで追いつく）．

### 4c-2. リセットの位置合わせの検査と探す範囲
- 探す半径 = min(`reset.max_search_radius`（5 m），1 m ＋ `reset.max_speed`（1.5 m/s）× 最後に OK だった時刻からの経過時間)．
  上限 5 m は利用者の指定ではなく追加した（探索の時間は半径の 2 乗で増え，worker が止まるため）．
- 順に：局所的な探索（中心：今の FAST-LIO の姿勢 → 最後に OK だった姿勢．向き ±`reset.local_yaw_range_deg`（30°））→
  全周を探す初期化（中心：最後に OK だった姿勢，向き ±180°）．どれも一致率 ≥ 0.75 と 1 位と 2 位の差 ≥ 0.1 の検査をかける．
  「局所的な探索」と「全周を探す初期化」の違いを向きの範囲とした（解釈．位置の範囲はどちらも上の半径）．
- どれも通らなければリセットせず，LOST のまま WARN を出し，以後は自動ではやり直さない（2D Pose Estimate を待つ．入れ直して初期化に成功したら監視をやり直す）．

### 4c-3. DEGRADED で止める選択肢と検査の頻度
- FAST-LIO `localization.stop_tf_on`：none（既定）/ lost / degraded（DEGRADED と LOST）．`localization.stop_tf_when_lost: true` は stop_tf_on が none のとき lost と同じ（互換）．
  起動時のログで確かめた：stop_tf_when_lost:=true → `stop_tf_on lost`，stop_tf_on:=degraded → `degraded`，指定なし → `none`．
- guidedog `check.fl.check_rate_degraded`（5 Hz）：DEGRADED と LOST の間の検査の頻度．検査に 3 回続けて失敗で LOST なので，DEGRADED からは約 0.6 s で LOST になる．
- status が変わったときに，DEGRADED の理由（health（effct_feat_num），姿勢の跳び，NDT の検査）をログに出す．
- FAST-LIO はリセットの 5 s 後（`localization.reset.gravity_log_delay`）に，推定した重力と地図の重力の角度をログに出す（試験 4a 用）．

### 4c-5. 段階 4 の試験のやり直し（`run_stage4.sh`，2026/12/14，測った結果）
- gtest 4＋7 件合格．外乱なし：LOST 0 回，検査の一致率 0.895〜0.977，補正 最大 0.042 m / 0.35°．
- 外乱あり（歩行中のままリセット）×3：DEGRADED は外乱から +0.17〜+0.27 s（理由：姿勢の跳び），LOST は +0.57〜+0.82 s（検査が 5 Hz になったので段階 4 の +3.1 s より速い），
  リセットは局所（今の FAST-LIO の姿勢，半径 1.75 m 前後，±30°）で一致率 0.88〜0.96・2 位との差 0.44〜0.54，320〜494 ms．
  0.1 m・2° 以内に戻って保ったのは外乱から 1.20〜1.60 s，最後の 10 s は 0.0039 m / 0.15° 以内．
  inj2 だけ外乱の前から外乱なしの走行と最大 0.0100 m / 0.078° 違った（他の 2 回は 0.0000）．FAST-LIO の入力は同じはずで，原因は調べていない（未確認．初期位置が届くスキャンの違いか）．
- 既定（静止を待つ）で同じ外乱：LOST（+0.64 s）の後，歩いている間はリセットせず，LOST から 10.0 s で WARN（静止 0.00 s）．その間 FAST-LIO は発散し続け，
  最後の 10 s には 155 m・101° ずれた（TF も出し続ける．stop_tf_on が none のため）．ロボットが止まった後（46.6 s）リセットを始めたが，局所の 2 つは不合格
  （今の FAST-LIO の姿勢は発散していて一致率 0.00，最後に OK だった姿勢は 26.3 s 前で，向きが ±30° の外），全周の探索の途中で bag が終わった（結果なし）．
- stop_tf_on:=lost（歩行中のままリセット）：TF は 20.532 → 22.332 s の 1.80 s 止まり，追従は TF の最後から 0.55 s で「pose lost」（ABORTED）．
  1 回目はノードが多く CycloneDDS の参加者の番号が足りずに bag の再生が起動しなかったので，run_fl4.sh で試験の間だけ CYCLONEDDS_URI の上限を上げてやり直した．
- 既定値：FAST-LIO（enable false，bag 1）の /Odometry 618 姿勢と /cloud_registered 34410 点は 5141bc5 と**ビット単位で一致**．分離型は初期化 −171.3°・一致率 0.94・差 0.24，**LOST 0 回**．

### 4c-4. 姿勢の跳びの検出（案．実装していない）
今は 1 スキャンの位置と回転の変化そのもので判定している（0.3 m・25°）．旋回中は本物の回転が 1 スキャンで最大 11.74° あるので，閾値を下げられない．
案：そのスキャンの IMU の角速度（バイアスを引く）を積分した回転 ΔR_imu と，FAST-LIO の姿勢の変化 ΔR_fl の差 ‖log(ΔR_imuᵀ·ΔR_fl)‖（yaw だけなら差の yaw）で判定する．
本物の旋回は IMU にも出るので差は小さく（ジャイロのバイアスとノイズで 1 スキャン 0.1° 程度の見込み，未確認），説明のつかない跳びだけが残る．
- 材料：guidedog は /livox/imu を受けているので，localization/odom の stamp の間の角速度を積分できる（IMU→base_link の回転は TF）．
  FAST-LIO の中で行う（ESKF の予測と更新の差を見る）こともできる．
- 位置も同様に，IMU で予測した位置と比べる方法があるが，加速度の 2 回積分は歩行中に誤差が大きいので，位置は今の閾値のままがよいと考える（未確認）．
- 閾値は bag 2 の正常な走行での差の分布から決める．

## 段階 5 の判定基準（2026/12/14，走らせる前に決めたもの）
共通：1 倍速，bag 2，map_level2．bag 2 の正しい初期位置 base_link (−1.45, −0.05, yaw −2.988 rad = −171.20°)．`run_stage5.sh`．
「正しい姿勢」は真値が無いので，**外乱なしの統合型の走行（nom1）の localization/odom を同じ stamp で比べたもの**とする．
決定的であること：FAST-LIO 単体で `localization.initial_pose` を使う試験（3，8）は 2 回で RMS 1 mm 以下．NDT を通す試験（1，2，4，5，6）は 3 回走らせ，回どうしの差 RMS 0.05 m 以下．

| # | 試験 | 判定基準 |
|---|---|---|
| 1 | 分離型（mode 既定，map_level2）の localization/odom と統合型の localization/odom | xy の RMS 0.1 m 以下，最大 0.2 m 以下（統合型の 3 回それぞれ．分離型は sep1 を基準） |
| 2 | 初期化（guidedog が送った姿勢） | 正しい yaw との差 5° 以内，LOST 0 回（3 回とも） |
| 3 | 収束範囲（FAST-LIO 単体．位置を base_link の前に 0.25・0.5・1・2 m，yaw を 10・20・30・45・90° ずらす） | 判定なし（測定：0.1 m・2° 以内に入って保った時刻，最後の 10 s の差） |
| 4a | 歩行中のリセット（`reset.require_stationary:=false`，20 s に +0.5 m・+15°） | LOST を検知し，**外乱から 10 s 以内に正しい姿勢（0.1 m・2° 以内）に戻り，以降保つ**．**リセットの 5 s 後に推定した重力と地図の重力の差 1° 以下**（FAST-LIO のログ `reset +5.0 s`，guidedog が送ったリセットの分） |
| 4b | 静止中のリセット（既定，6 s に +0.5 m・+15°．静止区間は bag の開始から 12.45 s まで，初期化は約 3.2 s で終わる） | **静止区間の中でリセットが行われ**（guidedog が /fast_lio/initial_pose を送った時刻 < 12.45 s），正しい姿勢（0.1 m・2° 以内）に戻り以降保つ．**リセット直後の gravity_check 1° 以下**（FAST-LIO のログ `reset: gravity check vs this scan's mean acc`，guidedog が送ったリセットの分．静止中なので加速度計は重力だけ） |
| 4a・4b 共通 | | 記録：外乱から DEGRADED まで・LOST まで・回復までの時間，DEGRADED の理由，`stop_tf_on:=degraded` で TF が止まるまでの時間 |
| 5 | 壁を消す（x −7.5〜0.5，y 3.55〜4.3 の点 482 個．ロボットが 20〜25 s に 0.6 m 横を歩く廊下の北の壁） | 判定なし（測定） |
| 6 | 地図を半分に切る（x > −0.47 の点を除く．x の中央値で点の 50.3 %．ロボットは 24.1〜39.1 s に x > −0.47 の側にいる） | DEGRADED か LOST を検知すること．検知までの秒数（ロボットが入ってから）を記録 |
| 7 | 静止中の yaw の揺れ（4〜12 s，45〜49 s） | 判定なし（測定） |
| 8 | 処理時間：元（FAST-LIO 既定の地図作成モード，bag 2）と統合型 map_voxel 0.5・0 | 平均が元の 2 倍以下，最大 50 ms 以下．最大の時刻と点の数も記録 |
| 9 | gtest test_reset_state | 全件合格（置き換えると静止 1 s のずれ 0.01 m 未満，今の値のままだと 0.2 m 超） |

**試験 4 を 4a と 4b に分けた理由**：元の基準「gravity_check 1° 以下」は，加速度計の平均が重力だけを測っている（静止している）ことを前提にした検査で，
歩行中は加速度計に歩く加速度が入るため（段階 4 では |acc| 1.15〜1.23 g）物理的に成り立たない．結果を見て緩めたのではない．
歩行中は重力そのものを地図の重力と比べ（4a），gravity_check は静止中に行う（4b）．

**走らせる前に分かっていること**（段階 4 の後の変更の確認の走行，判定には使わない）：静止中に +0.5 m・+15° を送ると，FAST-LIO はそのスキャンの更新で戻ってしまい，
送った姿勢は localization/odom に現れず，DEGRADED にもならなかった（1 回）．そのとき 4b の「リセットが行われ」は満たせない．基準は変えずにそのまま走らせ，
静止中のリセットの経路は「追加の測定」（+1.5 m・+60°，判定しない）で確かめる．

## 段階 5：試験の結果（2026/12/14，`run_stage5.sh`，測った結果）
判定は上の「段階 5 の判定基準」（走らせる前に決めたもの）による．試験 6 の追加の測定は，走らせた後で足した（判定しない）．

| # | 結果 | 判定 |
|---|---|---|
| 1 | 分離型（sep1）との xy の差：RMS 0.0189 m，最大 0.0521 m（32.0 s），yaw 最大 0.71°（統合型の 3 回とも同じ）．分離型 3 回とも LOST 0 回 | **合格** |
| 2 | 送った姿勢 (−1.4396, −0.0406)，yaw −171.357°（正しい yaw との差 −0.157°），LOST 0 回（3 回とも） | **合格** |
| 1・2・7 の決定性 | 統合型 3 回の回どうしの差：RMS 0.005 mm，最大 0.087 mm | 合格 |
| 3 | 位置のずれ 0.25 m・0.5 m，yaw 10°・20° は戻った（0.1 m・2° 以内に入って保った時刻：最初から〜1.73 s，最後の 10 s の差 0.0025 m・0.10° 以下）．**位置 1 m・2 m，yaw 30°・45°・90° は戻らず発散**（最後の 10 s で 35〜1071 m）．ずらさない 2 回は RMS 0.000 mm | 測定 |
| 4a | 3 回とも：DEGRADED は外乱から +0.12〜+0.27 s（理由：姿勢の跳び．a2 は NDT の検査も），LOST +0.54〜+0.87 s，リセットは局所（今の FAST-LIO の姿勢，半径 1.60〜2.05 m）で一致率 0.88〜0.96・2 位との差 0.44〜0.54，317〜484 ms．**0.1 m・2° 以内に戻って保ったのは外乱から 1.20〜1.90 s**．**リセットの 5 s 後の重力と地図の重力の差 0.147〜0.206°**．OK に戻ったのは +3.07〜+3.62 s | 検知・10 s 以内・重力 1° 以下：**合格** |
| 4a の決定性 | 3 回の回どうしの差 RMS **107〜182 mm**（最大 1.64〜1.91 m）．区間に分けると，外乱の前 0.0000 m，**20.03〜22.5 s（外乱から戻るまで）RMS 0.46〜0.78 m**，22.5〜25 s 0.013 m，25 s 以降 0.0013〜0.0016 m | **不合格**（RMS 0.05 m 以下） |
| 4b | 3 回とも：FAST-LIO は外乱を入れたスキャンの更新で自分で戻り（0.1 m・2° 以内に入って保ったのは外乱から 0.70 s），DEGRADED にも LOST にもならず，**guidedog のリセットは行われなかった**．よって「リセット直後の gravity_check」は無い（外乱そのものを反映したときの値は 0.350°）．回どうしの差 0.000 mm | **不合格**（リセットが行われない） |
| 4b 追加の測定（+1.5 m・+60°，判定しない） | 3 回とも：DEGRADED +0.11〜+0.29 s，LOST +0.71〜+0.76 s，**静止中のリセット**（静止 5.7 s，生のスキャン 20 個）．局所（今の FAST-LIO の姿勢）は一致率 0.62・差 0.02 で不合格，局所（最後に OK だった姿勢）が一致率 0.93・差 0.23 で合格，1017〜1027 ms．送ったのは 7.80〜7.82 s（静止区間の中）．**gravity_check 0.351°**（初期化のときの加速度とは 0.322°），5 s 後の重力の差 0.130°．0.1 m・2° 以内に戻って保ったのは外乱から 1.80 s．回どうしの差 0.000 mm | — |
| TF（stop_tf_on: degraded） | 4a：TF の最後の stamp 20.133 s（外乱を反映したスキャン）で止まり 3.0〜3.6 s 途切れた．4b 追加：最後 6.132 s，3.9〜4.0 s 途切れた．どちらも **跳んだスキャンそのものの TF は 1 回出てから止まる**（status は guidedog が跳びを見てから決めるため） | 記録 |
| 5 | 3 回とも DEGRADED・LOST なし．外乱なしの走行との差 最大 0.0178 m / 0.794°．初期化の yaw の差 −0.312°．回どうしの差 0.000 mm | 測定 |
| 6 | **3 回とも初期化が失敗**（一致率 0.74，必要 0.75）．追従が始まらず，検知の試験ができなかった | **不合格**（試験の設計の誤り：切る位置がロボットの初期位置から 1 m しかなく，初期化に必要な地図が残らなかった） |
| 6 追加の測定（x > 1.0 を除く．点の 36.9 %．判定しない） | 3 回とも初期化は成功（yaw の差 −0.034°）．**DEGRADED 21.30〜22.17 s**（理由：NDT の検査），LOST はその 0.40 s 後．ロボットが x > 1.0 に入るのは 24.93 s で，**入る 2.8〜3.6 s 前に検知**（そのときの姿勢の差は外乱なしの走行と 0.03 m 程度）．その後は外乱なしの走行と最大 6.4 m ずれた．歩いている間はリセットせず（LOST から 10 s で WARN），止まった後（約 46.6 s）に局所の探索で一致率 0.80・差 0.25 で合格して送ったが，bag の終わり（49.4 s）に近く，戻ったかは確かめられなかった．回どうしの差 0.000 mm | — |
| 7 | 4〜12 s：yaw の標準偏差 0.1025°，最大−最小 0.4983°，位置の最大−最小 0.025 / 0.014 m．45〜49 s も記録（run の出力） | 測定 |
| 8 | 元（地図作成モード，bag 2）：平均 2.32 ms，最大 3.52 ms（t=20.40 s，歪み補正後 6232 点，間引き後 987 点）．map_voxel 0.5：平均 2.20 ms，最大 3.04・2.86 ms（ikd-tree 3021 点）．map_voxel 0：平均 2.43・2.44 ms（元の 1.05 倍），最大 3.17・3.28 ms（12792 点）．2 回の差 0.000 mm | **合格**（平均 2 倍以下，最大 50 ms 以下．0.5・0 とも） |
| 9 | 4 件合格．静止 1 s のずれ：置き換え 0.0000 m，今の値のまま 0.4810 m | **合格** |

### 5-1. 考察（未確認）
- **4a の決定性**：リセットの位置合わせ（317〜484 ms）の間に届くスキャンの数が回ごとに違い，送る姿勢と FAST-LIO が反映するスキャンが変わる．そのため外乱から戻るまでの約 2.5 s だけ軌跡が大きく違い（RMS 0.46〜0.78 m），戻った後は 1〜2 mm．
  歩行中のリセットは処理時間に結果が左右されるので，ビットや数 cm の再現は元々できない設計と考える．判定は不合格のままにし，基準を「戻った後の区間」に限るかは利用者の判断．
- **4b**：静止中は 1 スキャンの点が地図と十分重なり，+0.5 m・+15° は FAST-LIO の更新の引き込みの範囲に入る（試験 3 でも 0.5 m・20° までは戻った）．
  静止中のリセットの経路は追加の測定で動いた（gravity_check 0.351°）．試験 4b を「FAST-LIO が自分で戻れない外乱（試験 3 で戻らなかった大きさ）」で行うかは利用者の判断．
- **試験 3 と 4a**：FAST-LIO 単体の引き込みの範囲は位置 0.5〜1 m，yaw 20〜30° の間．それを超えると発散するので，監視とリセットが要る．
- **試験 6 の追加の測定**：地図の無い場所に近づくと，入る前から検査の一致率が下がって検知した．歩行中は静止を待つ設定のためリセットせず，その間 FAST-LIO は最大 6.4 m ずれ，
  TF も出し続けた（stop_tf_on: none）．実機では stop_tf_on と，経路追従が status を読む改修が要る．
- **跳んだスキャンの TF**：stop_tf_on: degraded でも，跳んだ姿勢の TF が 1 回出る．止めるには FAST-LIO の中で跳びを見る必要がある（4c-4 の案と同じ所で判定できる）．

## 段階 5 のやり直し（2026/12/14，利用者の判断）
段階 5 の 4a・4b・6 を基準を決め直してやり直す．上の段階 5 の結果（4a の決定性の不合格を含む）は記録としてそのまま残す．

### 5b-1. 元の 4a で，リセットを送ったときに FAST-LIO がすでに戻っていたか（測った結果，段階 5 の a1〜a3 を解析）
試験 3 で FAST-LIO は位置 0.5 m・yaw 20° 以下のずれなら自力で戻ったので，元の外乱（+0.5 m・+15°）では，FAST-LIO が戻りかけているところにリセットが割り込んだ可能性があった．
nom1 と同じ stamp で比べた誤差（外乱は 20.03 s）：

| 走行 | guidedog がリセットを送った時刻 | 送る直前の誤差 | 送る前に 0.1 m・2° 以内に入ったか |
|---|---|---|---|
| a1 | 20.92 s（外乱から +0.89 s） | 1.393 m / 10.82° | 入っていない |
| a2 | 21.07 s（+1.04 s） | 1.548 m / 11.34° | 入っていない |
| a3 | 21.42 s（+1.39 s） | 1.789 m / 12.68° | 入っていない |

外乱の後，誤差は 0.59 m（+0.1 s）→ 0.85 m（+0.2 s）→ 1.11 m（+0.4 s）→ 1.39 m（+0.7 s）と**広がり続けた**．歩行中（20 s）の +0.5 m・+15° では FAST-LIO は自力で戻っておらず，
リセットは戻りかけている所に割り込んだのではない．静止中（4b，6 s）の同じ外乱では 0.70 s で自力で戻ったので，引き込みの範囲は静止中と歩行中で違う（考察，未確認：歩行中は動きの予測の誤差が加わる）．

### 5b-2. 判定基準（走らせる前に決めたもの）
共通：1 倍速，bag 2，map_level2，`stop_tf_on:=degraded`，`localization.map_voxel` は新しい既定（0，間引かない．利用者の判断：段階 1 で間引かないほうが分離型との差が小さく（yaw の差の最大 0.79° → 0.47°），処理時間の差は 0.2 ms 程度）．`run_stage5b.sh`．
「正しい姿勢」は**同じ設定（map_voxel 0）の外乱なしの統合型の走行（n1）の localization/odom を同じ stamp で比べたもの**．
外乱は試験 3 で FAST-LIO が自力で戻らなかった大きさにする：**+1.0 m・+30°（境目の近く）と +1.5 m・+60°**．
+1.5 m・+60° の静止中（4b）は，段階 5 の「4b 追加の測定」ですでに一度見ている（リセットが働き，gravity_check 0.351°，1.80 s で戻った）．

| # | 試験 | 判定基準 |
|---|---|---|
| 4a | 歩行中のリセット（`reset.require_stationary:=false`，20 s に外乱．外乱 2 通り × 3 回） | LOST を検知し，**外乱から 10 s 以内に正しい姿勢（0.1 m・2° 以内）に戻り以降保つ**．**リセットの 5 s 後に推定した重力と地図の重力の差 1° 以下**（FAST-LIO のログ `reset +5.0 s`，guidedog が送ったリセットの分）．6 回すべて |
| 4a の決定性 | 同じ外乱の 3 回の回どうしの差（全区間） | **RMS 0.05 m 以下**（外乱ごとに，1 回目と 2・3 回目）．あわせて，戻った後の区間（2 回のうち遅い方が正しい姿勢に戻った時刻の 5 s 後以降）の差を「測定のみ」で出す |
| 4b | 静止中のリセット（既定 `reset.require_stationary:=true`，6 s に外乱．外乱 2 通り × 3 回） | **静止区間の中でリセットが行われ**（guidedog が /fast_lio/initial_pose を送った時刻 < 12.45 s），正しい姿勢（0.1 m・2° 以内）に戻り以降保つ．**リセット直後の gravity_check 1° 以下**．6 回すべて |
| 6 | 周回の途中だけを地図から消す（下の図．`reset.require_stationary:=false`，3 回） | 地図の外に出たことを **DEGRADED または LOST として検知**し，**地図の中に戻った後に正しい姿勢（0.1 m・2° 以内）に戻り以降保つ**（bag の終わりまで）．記録：検知の時刻，リセットの時刻，戻った時刻 |
| 4a・4b・6 共通 | | 記録：外乱から DEGRADED まで・LOST まで・回復までの時間，DEGRADED の理由，TF が途切れた時間 |
| map_voxel | 既定を 0 にした FAST-LIO の地図作成モード（enable false，bag 1） | /Odometry と /cloud_registered が改修前（5141bc5）と**ビット単位で一致** |

**試験 6 の地図（map_level2_ne）**：map_level2 から **x > 0.5 かつ y > 0.5 の点（z はすべて）を除く**（2576 点，20.1 %）．
bag 2 は出発点 (−1.45, −0.05) から西 → 北の廊下 → 東 → 南 → 出発点に戻る周回で，ロボットがこの範囲にいるのは **24.5〜29.2 s**（周回の途中の北東の角）．
出発点（初期化のスキャンの位置）は範囲の外で 2.0 m 離れており，周回の終わりの区間（30〜49 s，y < 0.5 の南側）と，その区間から見える南側と西側の壁は残る．
段階 5 の half（x > −0.47，50.3 %）は初期化が一致率 0.74 で失敗し，cut1（x > 1.0，36.9 %）は初期化が成功したので，それより除く点が少ないこの範囲なら初期化は通ると見込む（未確認）．

![試験 6 の地図](fig/stage5b_test6_map.png)

### 5b-3. slam.launch.py への組み込み（guide_dog_robot，feature/prior-map-localization）
- 引数 `localization_mode`（`mapping` / `prior_map`，既定 `mapping`）．`mapping` は変更前と同じものを起動する（`OpaqueFunction` で変更前と同じ Node を返す）．
- `prior_map`：FAST-LIO（`localization.enable`，`extrinsic.base_to_imu.enable`，`extrinsic.publish_static_tf`）と guidedog_localization（`mode: fastlio_prior_map`）を起動．
  静的 TF map→camera_init と body→base_link（static_transform_publisher）は起動しない．TF は map→body（FAST-LIO）と body→base_link・body→livox_frame（FAST-LIO の静的 TF）．
  既定：`stop_tf_on:=degraded`，`reset_require_stationary:=true`（実機向けの安全側），`map_path` は map_level2，`map_voxel:=0.0`．base_odom_node は同じノード（`use_sim_time` だけ渡す）．
- bag で試すための引数：`use_livox_driver`（既定 true），`use_sim_time`（既定 false），`use_initial_pose_param`・`init_x`・`init_y`・`init_yaw`．RViz は `localization_rviz`
  （launch の引数は include した launch と共有されるので，mapping.launch.py の `rviz` と同じ名前にしない）．
- guidedog_localization は slam_ws にあるので，prior_map のときは slam_ws の setup.bash も source する（package.xml には足していない）．

判定基準（走らせる前に決めたもの）：

| 確認 | 判定基準 |
|---|---|
| mapping が変更前と同じか（`check_slam_mapping.sh`） | 変更前（main）と変更後を起動し，子プロセスのコマンド行（launch の一時パラメータファイルはその中身）が**すべて同じ** |
| prior_map の TF（`run_slam4.sh`，`tf_graph_check.py`） | **子のフレームごとに親が 1 つ**，同じ組が /tf と /tf_static の両方に無い，map→camera_init が無い |
| prior_map の結果（bag 2 を Livox ドライバの代わりに再生，3 回） | raw_bag_fastlio_prior_map.launch.py の同じ設定の走行（5b-2 の n1：stop_tf_on degraded，静止を待つ，map_voxel 0）と比べ，localization/odom の**位置の差 RMS 0.05 m 以下**（決定性の基準と同じ），LOST 0 回，初期化の yaw の差 5° 以内 |
| base_odom_node と経路追従（同じ 3 回．bag の開始から 14 s に ~/start） | /odom_base が出続ける（初めて出てから bag の終わりまでの受け取りの途切れ 0.5 s 未満），追従が始まり，**bag の終わりまで「pose lost」と「stop:」が出ない** |

### 5b-4. 試験の結果（`run_stage5b.sh`，2026/12/14，測った結果）
判定は 5b-2・5b-3 の基準（走らせる前に決めたもの）による．

| # | 結果 | 判定 |
|---|---|---|
| map_voxel | 既定 0 の FAST-LIO（地図作成モード，bag 1）：/Odometry の csv が改修前（5141bc5）と `cmp` で一致，/cloud_registered（34410 点）も一致 | **合格** |
| 外乱なし（基準 n1，map_voxel 0） | 3 回とも LOST 0 回，初期化の yaw の差 −0.157°．回どうしの差 RMS 0.900 mm，最大 12.3 mm（段階 5 の map_voxel 0.5 では 0.005 mm．違いの原因は調べていない）．分離型との差（測定のみ）：xy RMS 0.0167 m，最大 0.0464 m，yaw 最大 0.56°（段階 5 の 0.5 では 0.0189 m・0.71°） | 記録 |
| 4a（+1.0 m・+30°） | 3 回とも：DEGRADED +0.14〜+0.19 s（姿勢の跳び），**LOST +0.56〜+0.79 s**，リセットは局所（今の FAST-LIO の姿勢）で一致率 0.88〜0.96・差 0.38〜0.47．**0.1 m・2° 以内に戻って保ったのは外乱から 1.20〜1.40 s**．**リセットの 5 s 後の重力の差 0.082〜0.389°** | **合格** |
| 4a（+1.5 m・+60°） | 3 回とも：DEGRADED +0.19〜+0.29 s，**LOST +0.71〜+0.79 s**．局所（今の FAST-LIO の姿勢）は一致率 0.53〜0.55・差 0.01〜0.03 で不合格，局所（最後に OK だった姿勢）が一致率 0.88〜0.95 で合格．**戻って保ったのは外乱から 1.40〜1.90 s**．**5 s 後の重力の差 0.325〜0.408°** | **合格** |
| 4a の決定性 | +1.0 m・+30°：1 回目との差 RMS **78.8・117.3 mm**（最大 1.20 m）．+1.5 m・+60°：**260.2 mm**・0.000 mm．戻った後の区間（測定のみ）：RMS 0.69〜1.40 mm，最大 2.2〜6.4 mm | **不合格**（RMS 0.05 m 以下） |
| 4b（+1.0 m・+30°） | 3 回とも：DEGRADED +0.11〜+0.21 s，LOST +0.51〜+0.84 s，**静止中のリセット**（静止 5.45〜5.77 s，生のスキャン 20 個），局所（今の FAST-LIO の姿勢）一致率 0.93．**送った時刻 7.07〜7.67 s（< 12.45 s）**，戻って保ったのは外乱から 1.10〜1.70 s．**リセット直後の gravity_check 0.237〜0.269°** | **合格** |
| 4b（+1.5 m・+60°） | 3 回とも：DEGRADED +0.11〜+0.26 s，LOST +0.76〜+0.89 s，静止中のリセット，局所（今の FAST-LIO の姿勢）は一致率 0.63 で不合格，局所（最後に OK だった姿勢）一致率 0.93．**送った時刻 7.82〜8.50 s**，戻って保ったのは 1.80〜2.50 s．**gravity_check 0.326〜0.351°** | **合格** |
| 4b の回どうしの差（判定しない） | +1.0 m・+30°：171.4 mm・171.4 mm（2・3 回目は同じ）．+1.5 m・+60°：0.000 mm・247.3 mm．LOST になる時刻（検査の時刻）が回ごとに違い，リセットの時刻も 0.6 s 程度違う | 記録 |
| 6 | 3 回とも初期化は成功（yaw の差 −0.107°）．**DEGRADED 21.17〜21.39 s**（NDT の検査），LOST はその 0.40 s 後．ロボットが範囲に入るのは 24.53 s で，**入る 3.1〜3.4 s 前に検知**．歩行中のリセットは局所・全周とも一致率 0.56〜0.64 で検査を通らず，**リセットしなかった**（LOST のまま）．FAST-LIO は自分で正しい姿勢を保ち（外乱なしの走行との差 最大 0.129 m / 1.35°，25.23〜25.63 s だけ 0.1 m を超えた），**25.73 s 以降は 0.1 m・2° 以内を bag の終わりまで保った**．範囲を出たのは 29.23 s，**検査に続けて合格して LOST → OK に戻ったのは 30.27〜30.37 s**．TF は 9.0〜9.2 s 止まった（stop_tf_on: degraded）．回どうしの差 RMS 1.96 mm | **合格**（検知した，範囲を出た後に正しい姿勢を保った）．ただしリセットで戻ったのではない |
| TF（stop_tf_on: degraded） | 4a：外乱を反映したスキャン（20.133 s）の TF が 1 回出てから 3.0〜4.0 s 途切れた．4b：6.132 s の後 3.2〜4.5 s 途切れた | 記録 |

**考察（未確認）**
- **4a の決定性**：外乱を大きくしても，回どうしの差は外乱から戻るまでの区間だけにあり，戻った後は 1〜6 mm．どのスキャンでリセットを送るかが，guidedog の検査とリセットの処理時間（別スレッド，壁時計）で決まるため．
  +1.5 m・+60° の 1 回目と 3 回目は同じスキャンでリセットし，差は 0 だった．全区間を基準にする限り，歩行中のリセットはこの基準を満たせない．
- **試験 6**：地図を 20 % 消しても FAST-LIO は残った地図で正しく追えており，LOST は「地図と合わない点が多い」ことの検知で，姿勢が外れたことの検知ではなかった．
  リセットが検査を通らなかった（一致率 0.56〜0.64）のは，地図の無い所のスキャンを使ったためで，誤った姿勢を送らなかったのは正しい動き．
  一方で TF が 9 s 止まり，その間ロボットは止まる（stop_tf_on: degraded）．地図が無い場所を通る経路では，この止まり方が実用上の問題になりうる．
- 試験 6 は「FAST-LIO が外れた後にリセットで戻る」場面は試せていない（外れなかったため）．
- 外乱なしの回どうしの差（0.9 mm）：n2・n3 と 5b-5 の s1〜s3 は互いに同じで，n1 だけが違う（2 通りの結果に分かれる）．

### 5b-5. slam.launch.py の確認の結果（`run_slam_check.sh`，測った結果）

| 確認 | 結果 | 判定 |
|---|---|---|
| mapping が変更前と同じか | 変更前（main）と変更後で，子プロセス（livox_ros_driver2_node，fastlio_mapping，rviz2，static_transform_publisher ×2，base_odom_node）のコマンド行と一時パラメータファイルの中身がすべて同じ．launch のログの起動・終了の行も同じ（この PC には LiDAR と画面が無いので，どちらも Livox ドライバは「Init lds lidar fail」，rviz2 は終了コード −6） | **合格** |
| prior_map の TF | 3 回とも：/tf は map→body だけ（laser_mapping），/tf_static は body→base_link・body→livox_frame だけ（laser_mapping）．**子ごとに親は 1 つ，/tf と /tf_static の重なりなし，map→camera_init なし**．（guidedog_localization も /tf の publisher を持つが，組は出していない） | **合格** |
| prior_map の結果 | 3 回とも LOST 0 回，初期化の yaw の差 −0.157°．raw_bag_fastlio_prior_map.launch.py の n1 との差：**位置 RMS 0.900 mm**，最大 12.3 mm，回転 最大 0.066°（n1 と n2・n3 の差と同じ） | **合格** |
| base_odom_node と経路追従 | 3 回とも：/odom_base 463 個（3.17〜49.37 s），**受け取りの途切れ 最大 0.300〜0.325 s**．~/start は 14.02 s に成功，**「pose lost」0 回，「stop:」0 回**，bag の終わりまで追従の周期の出力が続いた | **合格** |

**試験の途中で見つけた誤り（測った結果）**：`run_fl4.sh` が終わった後に残ったノードを止める所で，追従ノードのプロセス名を `trajectory_tra` としていたが，
実際の comm は `trajectory_trac`（15 文字）で，**追従ノードが止まらず残っていた**（段階 4 とそのやり直しの `stop_tf_on:=lost` の走行で起動した 5 個が約 3 時間）．
`run_fl4.sh`・`run_slam4.sh` を直し，残っていたノードを止めてから 5b-5 をやり直した（上の表はやり直した結果．最初の走行では ~/start に古いノードが「already running」と答えた）．
段階 5・5b の走行は追従ノードも base_odom_node も起動せず /odom_base が無かったので，残っていたノードは何も受け取らず，試験用のトピック /stage4_test/sport_request 以外に出すものもない．
自己位置推定への影響は CPU と DDS の探索の分だけと考える（未確認）．段階 4 の `stop_tf_on:=lost` の結果は，その走行で起動したノードのログから読んだもの．

## 既知の制約（2026/12/14，利用者の判断）
- **歩行中のリセットは決定的でない（4a の決定性は不合格のまま記録し，改修しない）**．リセットを送るスキャンが guidedog の処理時間（別スレッドの検査と探索）で
  回ごとに 1〜2 個ずれるため，歩行中のリセットでは全区間の差が基準（RMS 0.05 m）を満たせない（5：107〜182 mm，5b：79〜260 mm）．
  戻った後の区間の差は 0.7〜1.4 mm で，結果はそろう．同じスキャンで送った回どうしの差は 0（5b の +1.5 m・+60° の 1 回目と 3 回目）．
- 地図の無い場所では，位置が正しくても DEGRADED・LOST になり，`stop_tf_on: degraded` で TF が止まる（5b の試験 6 で 9 s）．
  経路は地図の中に限るという前提のもとでは正しい動きとし，実機でも `stop_tf_on: degraded` のまま使う．

## 段階 5 の後：guidedog_localization を guide_dog_robot に移す（2026/12/14，利用者の判断）

### 5c-1. 移した後の確認の判定基準（走らせる前に決めたもの，`run_relocate_check.sh`）
移した後（guidedog_localization は go2_mpc_ws の install，bag は `$GUIDEDOG_DATA`）に，5b の試験 1 と 4b を走らせ，移す前（5b の出力）と比べる．

| 試験 | 判定基準 |
|---|---|
| 1（統合型 ×2，分離型 ×1） | 統合型の各回が，移す前の n1 か n2 の**どちらかと位置の差 RMS 0.05 m 以下**．分離型が移す前の sep1 と xy の差 RMS 0.05 m 以下．分離型との差が試験 1 の基準（RMS 0.1 m 以下，最大 0.2 m 以下）を満たす |
| 4b（+1.0 m・+30°，+1.5 m・+60° 各 ×2） | 4 回とも 5b-2 の 4b の基準を満たす（移す前と同じ判定）．移す前の 3 回との位置の差は記録する（移す前も回によって 2 通りに分かれたので判定しない） |

### 5c-2. 移したもの（2026/12/14）
- **guidedog_localization**：guide_dog_robot の feature/prior-map-localization に `git subtree add --prefix=guidedog_localization`（`--squash` なし）で取り込んだ．
  マージコミットの 2 番目の親から，手元のリポジトリの 889b1a0〜cda7dde の 11 コミットがそのまま残る（`git log <マージ>^2`）．
  `maps/map_level2.pcd`・`.yaml` だけをリポジトリに入れ（`.gitignore` の `!/maps/*.pcd`），launch の `map_path` の既定をそこにした．
- **~/slam_ws/src/guidedog_localization**：（このときは）消さずに `COLCON_IGNORE` を置いた（5c-4 で消した）．`~/slam_ws/build`・`install` の guidedog_localization は scratch に移した
  （残っていると source の順番で使われる方が変わる）．go2_mpc_ws でビルドし，`ros2 pkg prefix guidedog_localization` が
  `~/go2_mpc_ws/install/guidedog_localization` を指すこと，slam_ws だけを source すると見つからないことを確かめた．
- **bag**：`~/guidedog_data/bag/` にコピーした（33 ファイル，605 MB．`diff -r` と sha256 で同じことを確かめた．元の `bag/` は消していない）．
- **スクリプト**：`test/guidedog_env.sh`（`GUIDEDOG_DATA`，`SLAM_WS`，`GO2_WS`，`GUIDEDOG_SRC`）を source するようにし，bag の場所は
  `${GUIDEDOG_DATA:-$HOME/guidedog_data}` にした．base_odom_node と guidedog_bringup は scratch のビルドではなく go2_mpc_ws の install を使う．

### 5c-3. 移した後の確認の結果（`run_relocate_check.sh`，測った結果）

| 試験 | 結果 | 判定 |
|---|---|---|
| 1 | 統合型 2 回とも，**移す前の n2 とビット単位で一致**（RMS 0.000 mm．n1 とは 0.900 mm）．分離型は移す前の sep1 と xy の差 RMS 0.333 mm，最大 1.5 mm．分離型との差 xy RMS 0.0168 m，最大 0.0471 m，yaw 最大 0.56°（移す前 0.0167 m・0.0464 m）．LOST 0 回，初期化の yaw の差 −0.157° | **合格** |
| 4b | 4 回とも：LOST +0.76〜+0.89 s，静止中のリセット（静止 5.70〜5.81 s），**送った時刻 7.35〜8.47 s（< 12.45 s）**，戻って保ったのは外乱から 1.30〜2.50 s，**gravity_check 0.269〜0.326°** | **合格**（移す前と同じ判定） |
| 4b の移す前との差（判定しない） | +1.0 m・+30° の 1 回目と +1.5 m・+60° の 2 回目は移す前の回とビット単位で一致．残りの 2 回はリセットの時刻（7.35 s，7.85 s）が移す前のどの回とも違い，差 RMS 74〜236 mm | 記録 |

### 5c-4. 古い控えと元の bag を消した（2026/12/14，利用者の判断）
- 消す前の確認（測った結果）：`~/guidedog_data/bag/` と元の `bag/` の 33 ファイルの sha256 が同じ（コピーしたときの値とも同じ）．
  guide_dog_robot のリモートの feature/prior-map-localization（`git fetch` の後，先頭 1458ff7）に 35b37ec と 889b1a0〜cda7dde の 11 コミットがある．
- `~/slam_ws/src/guidedog_localization` をディレクトリごと消した（元の `bag/` と，guide_dog_robot に入れていない README の注記のコミット 24c7e6e も一緒に消えた）．
  scratch に移していた slam_ws の build・install の guidedog_localization も消した．bag は `~/guidedog_data/bag/` だけ．
- 消した後に slam_ws（fast_lio）と go2_mpc_ws（guidedog_localization，guidedog_odometry，guidedog_bringup）をビルドし直した：
  `ros2 pkg prefix guidedog_localization` は `~/go2_mpc_ws/install/guidedog_localization`，slam_ws だけを source すると見つからない．
  go2_mpc_ws の setup.bash だけでも fast_lio（slam_ws）が見つかる．slam_ws を source せずに guidedog_localization をビルドすると fast_lio が見つからず失敗する．
- 試験 1（`run_relocate_check.sh 出力dir 移す前 only1`，基準は 5c-1）：統合型 2 回とも移す前の n2 とビット単位で一致，分離型は移す前と RMS 0.325 mm，
  分離型との差 xy RMS 0.0168 m・最大 0.0471 m，LOST 0 回，初期化の yaw の差 −0.157° → **合格**（5c-3 と同じ結果）．

## 地図と経路の座標（2026/12/14 の判断）
- 以降の段階と試験は map_level2 を使う．
- **今後使う地図を 1 つに決め，経路はその地図の座標で定義すること．** 地図を作り直すと座標が少し変わる：
  map_level と保存時に水平化した地図（今のコード）とでは並進が約 5 cm 違う（3b-5）．地図を替えたら経路も定義し直す．

## 次にやるべきこと
- 閾値はすべて bag 2（2026/12/02，1 か所，1 日）だけから決めた暫定値（guidedog の `check.*`，`check.fl.*`，`reset.*`，FAST-LIO の `localization.*`）．
  別の日・別の場所の bag で見直す．
- 経路追従（go2_trajectory_tracker）が /localization/status を読んで止まるようにする（範囲外．段階 0 の判断 6）．
- **stop_tf_on: degraded でも，跳んだスキャンの TF が 1 回だけ出てから止まる**（段階 5 の TF の記録）．経路追従は一度だけ誤った姿勢を受け取る．
  status は guidedog が跳びを見てから決めるため．止めるには FAST-LIO の中で跳びを見る必要がある（4c-4 の案と同じ所で判定できる）．
- **実機の走行**：誤って止まった回数（stop_tf_on: degraded で，位置は正しいのに DEGRADED・LOST になった回数と場所）を記録する．
- **地図が無く，しかも FAST-LIO が外れる場面**を実機の走行で確かめる（5b の試験 6 では FAST-LIO が外れず，リセットで戻る場面は試せなかった．
  「外れてからリセットで戻る」は 4a で確かめた）．
- 加速度のバイアスを別の日の bag で再評価する（3b-4 の y の不合格（判定保留））．較正用に，静止 30 s とその場での旋回を数回含む走行を録る．
- 分離型（mode 既定）で，/Odometry の pose.covariance を座標系を直さずに /localization/odom に写している（3b-6）．今は読むノードが無いので直していない．
  使うノードができたら，map・base_link の軸に直す．
