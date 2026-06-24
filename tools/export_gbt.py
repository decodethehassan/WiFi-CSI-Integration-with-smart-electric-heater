#!/usr/bin/env python3
"""
tools/export_gbt.py
====================
Train a GradientBoostingClassifier on hd_detect CSV logs and export
the result as a C header that replaces the stub in hd_model.h.

Usage
-----
    python3 export_gbt.py  --csv capture.csv  --out ../components/hd_detect/include/hd_model_gbt.h

The generated header defines:
    HD_GBT_N_TREES   – number of trees (replaces the 0 stub)
    HD_GBT_BIAS      – initial bias from training
    HD_GBT_LR        – learning rate used during training
    HD_GBT_TREES[]   – array of hd_tree_node_t arrays

Include hd_model_gbt.h BEFORE hd_model.h to override the stub arrays.

CSV format expected
-------------------
The script reads ML lines from idf.py monitor output:

    ML,<ts_us>,<phase>,<rule_x1k>,<lr_x1k>,<f0>..<f8>,<M>,<eres_z>,<spread_z>,<breath>,<micro>,<phase_var>,<coh>

And PROTO lines for ground-truth labels:

    PROTO,<env>,<step>,<label_id>,<label>,<remain_s>,<ts_us>

Label mapping:  OCCUPIED_* → class 1,  EMPTY_* → class 0

Requirements
------------
    pip install scikit-learn numpy pandas
"""

import argparse
import textwrap
import numpy as np
import pandas as pd
from sklearn.ensemble import GradientBoostingClassifier
from sklearn.model_selection import cross_val_score
from sklearn.preprocessing import StandardScaler

# ── Feature names (must match hd_detect.c feat[] order) ───────────────────────
FEAT_NAMES = [
    "f0_mz_mean_1s", "f1_mz_max_1s",  "f2_mz_var_1s",
    "f3_rssi",        "f4_mz_mean_5s", "f5_mz_var_5s",
    "f6_mz_mean_20s", "f7_mz_var_20s", "f8_mz_diff_1_5s",
    "breath_e",       "micro_e",        "phase_var",       "coherence",
]
N_FEAT = len(FEAT_NAMES)   # 13


def load_csv(path: str):
    """Parse monitor output CSV into a DataFrame of (ts_us, feat[13], label)."""
    ml_rows    = []
    proto_rows = []

    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.strip()
            if line.startswith("ML,"):
                parts = line.split(",")
                if len(parts) < 4 + N_FEAT:
                    continue
                ts  = int(parts[1])
                # columns: ML, ts, phase, rule_x1k, lr_x1k, f0..f8, M, eres_z, spread_z, breath, micro, phase_var, coh
                # index:    0   1    2       3         4     5..13  14   15       16        17     18     19         20
                feat_start = 5
                feat_end   = feat_start + N_FEAT
                if len(parts) < feat_end:
                    continue
                feats = [float(x) for x in parts[feat_start:feat_end]]
                ml_rows.append((ts, *feats))

            elif line.startswith("PROTO,"):
                parts = line.split(",")
                if len(parts) < 6:
                    continue
                label_str = parts[3].strip().upper()
                ts        = int(parts[5])
                occ       = 1 if "OCCUPIED" in label_str else 0
                proto_rows.append((ts, occ))

    if not ml_rows:
        raise ValueError("No ML lines found in CSV.")
    if not proto_rows:
        raise ValueError("No PROTO lines found in CSV — need ground truth labels.")

    ml_df    = pd.DataFrame(ml_rows, columns=["ts"] + FEAT_NAMES)
    proto_df = pd.DataFrame(proto_rows, columns=["ts", "label"])
    proto_df.sort_values("ts", inplace=True)

    # Assign label to each ML row by nearest preceding PROTO timestamp
    labels = []
    for ts in ml_df["ts"].values:
        mask = proto_df["ts"] <= ts
        if not mask.any():
            labels.append(-1)   # before first label → drop
        else:
            labels.append(proto_df.loc[mask.idxmax(), "label"])

    ml_df["label"] = labels
    ml_df = ml_df[ml_df["label"] >= 0].copy()

    print(f"Loaded {len(ml_df)} ML samples  "
          f"(occupied={int((ml_df['label']==1).sum())}  "
          f"empty={int((ml_df['label']==0).sum())})")
    return ml_df


def train(df: pd.DataFrame, n_estimators=5, max_depth=3, lr=0.15):
    X = df[FEAT_NAMES].values.astype(np.float32)
    y = df["label"].values.astype(int)

    clf = GradientBoostingClassifier(
        n_estimators=n_estimators,
        max_depth=max_depth,
        learning_rate=lr,
        random_state=42,
    )
    scores = cross_val_score(clf, X, y, cv=5, scoring="f1")
    print(f"5-fold F1:  mean={scores.mean():.3f}  std={scores.std():.3f}")

    clf.fit(X, y)
    train_acc = clf.score(X, y)
    print(f"Train acc:  {train_acc:.3f}")

    # Platt scaling suggestion
    from sklearn.calibration import CalibratedClassifierCV
    cal = CalibratedClassifierCV(clf, cv="prefit", method="sigmoid")
    cal.fit(X, y)
    sigma = float(cal.calibrated_classifiers_[0].calibrators[0].a_)
    bias  = float(cal.calibrated_classifiers_[0].calibrators[0].b_)
    print(f"Platt σ={sigma:.4f}  b={bias:.4f}  "
          f"(write to NVS key hd_platt via provisioning tool)")

    return clf


def tree_to_c(tree_obj, tree_idx: int):
    """Convert one sklearn DecisionTree to a C array of hd_tree_node_t."""
    t     = tree_obj.tree_
    lines = []
    lines.append(f"static const hd_tree_node_t s_tree{tree_idx}[] = {{")
    for node in range(t.node_count):
        left  = int(t.children_left[node])
        right = int(t.children_right[node])
        if left == -1:   # leaf
            # Leaf value: sum over classes; GBT uses negative_gradient → value[0][0]
            val = float(t.value[node][0][0])
            lines.append(f"    {{ -1, 0.0f, {{0,0}}, {val:.6f}f }},  /* leaf {node} */")
        else:
            feat  = int(t.feature[node])
            thr   = float(t.threshold[node])
            lines.append(f"    {{ {feat}, {thr:.6f}f, {{{left},{right}}}, 0.0f }},")
    lines.append("};")
    return "\n".join(lines)


def export_header(clf, out_path: str, lr: float):
    n_trees = len(clf.estimators_)
    bias    = float(clf.init_.class_prior_[1]) if hasattr(clf, "init_") else 0.0
    # GBT init is LogOddsEstimator; bias = log(p/(1-p))
    try:
        p = clf.init_.class_prior_[1]
        bias = float(np.log(p / (1.0 - p + 1e-9)))
    except Exception:
        bias = 0.0

    parts = []
    parts.append(textwrap.dedent(f"""\
        /**
         * @file hd_model_gbt.h  (auto-generated by export_gbt.py — do not edit)
         * Include this file BEFORE hd_model.h to activate the GBT model.
         */
        #pragma once
        #include "hd_config.h"

        /* Override the stub constants from hd_model.h */
        #undef  HD_GBT_N_TREES
        #undef  HD_GBT_BIAS
        #undef  HD_GBT_LR
        #define HD_GBT_N_TREES  {n_trees}
        #define HD_GBT_BIAS     {bias:.6f}f
        #define HD_GBT_LR       {lr:.6f}f
    """))

    tree_arrays = []
    for i, est_arr in enumerate(clf.estimators_):
        # GBC estimators_[i][0] is the single tree for binary classification
        tree_obj = est_arr[0]
        parts.append(tree_to_c(tree_obj, i))
        tree_arrays.append(f"s_tree{i}")

    ptrs = ", ".join(f"(const hd_tree_node_t *){n}" for n in tree_arrays)
    sizes = ", ".join(
        str(clf.estimators_[i][0].tree_.node_count)
        for i in range(n_trees)
    )
    parts.append(f"\n#undef  HD_GBT_TREES")
    parts.append(f"#undef  HD_GBT_TREE_SIZES")
    parts.append(f"static const hd_tree_node_t *const HD_GBT_TREES[] = {{ {ptrs} }};")
    parts.append(f"static const int HD_GBT_TREE_SIZES[] = {{ {sizes} }};")

    content = "\n".join(parts) + "\n"

    with open(out_path, "w") as f:
        f.write(content)

    print(f"Written: {out_path}  ({n_trees} trees, {sum(int(s) for s in sizes.split(','))} total nodes)")


def main():
    ap = argparse.ArgumentParser(description="Export GBT from CSV logs to C header")
    ap.add_argument("--csv",  required=True,  help="idf.py monitor logfile.csv")
    ap.add_argument("--out",  required=True,  help="output .h path")
    ap.add_argument("--trees",    type=int, default=5,    help="n_estimators (default 5)")
    ap.add_argument("--depth",    type=int, default=3,    help="max_depth (default 3)")
    ap.add_argument("--lr",       type=float, default=0.15, help="learning rate (default 0.15)")
    args = ap.parse_args()

    df  = load_csv(args.csv)
    clf = train(df, n_estimators=args.trees, max_depth=args.depth, lr=args.lr)
    export_header(clf, args.out, args.lr)


if __name__ == "__main__":
    main()
