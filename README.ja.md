# JointProbe の使い方

URDF、MuJoCo の MJCF、OpenUSD のロボットモデルを2つ以上渡すと、全組み合わせで関節の可動域とリンクの動きを照合します。差が出た入力と位置のずれをブラウザで確認できます。事前の関節軌道、モーター定数、ROS、Isaac Sim、GPU は不要です。

```sh
jointprobe audit robot.urdf robot.usd robot.xml --html report.html
```

[Unitree H2 の公開ファイル](bench/AUDIT.md#real-model-files)で、USD と旧 MJCF、URDF と修正案の MJCF がそれぞれ共有フレーム上で一致しました。URDF と USD の比較では、手首のピッチ関節だけを 0.5 rad 回すと手の位置が **20.30 mm** 離れます。調べるリンクを先に指定する必要はありません。

![H2 の4ファイル6組を照合した結果。手の位置がずれる関節値を選択できる](docs/audit.png)

[ブラウザで H2 の6組を比較する](https://sige0002.github.io/jointprobe/audit.html)

## H2 で試す

Python 3.10 以上の仮想環境を使います。URDF と MJCF だけを使う場合は `python -m pip install .` で足ります。

```sh
git clone https://github.com/sige0002/jointprobe.git jointprobe
cd jointprobe
python -m pip install '.[usd]'
python bench/download.py --usd
jointprobe audit bench/input/ref/H2.urdf bench/input/assets/unitree_h2/H2_dae.usd \
  bench/input/before.xml bench/input/proposed.xml --shared --html h2.html
```

この例では差が見つかるため終了コードは 1 です。`h2.html` を開き、ファイルの組とリンクを選びます。`--at` に表示された値を渡すと、その姿勢だけを再計算できます。単位は回転が rad、直動が m です。

```sh
jointprobe audit bench/input/ref/H2.urdf bench/input/assets/unitree_h2/H2_dae.usd \
  --shared --at right_wrist_pitch_joint=-0.5 --json
```

| 終了コード | 意味 |
| --- | --- |
| 0 | 指定範囲の検査点、関節経路、可動域が許容差内 |
| 1 | 差を検出。未検査部分が残る場合もある |
| 2 | 差が確定しないまま検査が不完全、または入出力エラー |

通常は片方だけにあるリンクが残ると合格になりません。固定カメラの省略などが意図的なら `--shared` で両方にあるフレームだけを要求できます。どのフレームでも動作を確認できない関節は未検査として残ります。連動指などを除外した場合も表示されます。

## どんな差を見つけられるか

- **取り付け位置の違い**　OpenArm V2 では、左基台から求めた Z 方向 +697 mm の補正を固定すると、右腕を含む16フレーム、59姿勢すべてが許容差内に収まりました。補正前の判定を残し、連動する指4関節は未検査と表示します。include を持つ信頼できる MJCF には `--full` を指定します。
- **動いても気づかない可動域の違い**　ANYmal C では57姿勢で16フレームの動きが一致し、URDF で有限だった12関節の位置制限が USD では無制限でした。
- **変換後の回転軸のずれ**　H2 の USD に意図的に加えた運動・制限の変更6件では、JointProbe が6件、urdf2any が2件を検出しました。生の属性を比較する方法も6件を検出しましたが、運動が変化しない軸方向の平行移動も差として報告しました。質量と駆動剛性だけの変更2件を検出したのは urdf2any です。

[実ファイル20組の測定](bench/audit.csv)では、全軸を同時に正方向へ動かす簡易法と JointProbe が同じ66件のフレーム差を検出しました。この試験で活きたのは、再現する関節入力を絞り、複数の姿勢で据付差の影響を確認できた点です。[実験手順と失敗例](bench/AUDIT.md)も公開しています。

## 前提

共通の基台名を持つ木構造で、固定・回転・直動関節を扱います。USD の親側は `body0` で、各剛体の末尾名が一意である必要があります。参照先レイヤーを含むファイル一式を用意してください。入力には信頼できるモデルを使い、HTML の出力先には新しいファイル名を指定します。

USD の剛体や親の位置・姿勢はアニメーションできます。各剛体の合成変換を既定時刻、継承した変換を含む各キー時刻、隣接キーの中点で調べ、拡大縮小・鏡映・せん断を検出すると検査を中止します。継承をリセットした箇所から上は対象外です。連続する全時刻の保証はできません。関節フレーム・軸・有効状態・可動域は固定してください。

既定の許容差は位置 1 mm、姿勢 0.1°、可動域の上下限は 1e-5 rad または m です。有限個の姿勢を検査します。衝突・動力学・実機の挙動は検証範囲外です。実機へ指令を送りません。

[特定経路のアニメーション再生と MuJoCo 配列の検査](README.md#trace-one-urdf-to-mjcf-path)には `compare` を使います。既存の `compare` は可動域の差を警告として表示し、`--check-limits` を付けると終了判定にも含めます。`audit` は常に可動域を判定します。
