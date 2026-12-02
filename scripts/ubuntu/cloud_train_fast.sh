#!/usr/bin/env bash
# Fast Cloud GPU Training Script for TUST-iMaker SO-ARM101 (Ubuntu + RTX 4090 / A100)
# Usage:
#   export HF_TOKEN="hf_xxx"
#   export DATASET_REPO="iMakerLab/so101_pick_wangzai"
#   export POLICY="act"            # act | smolvla | pi05
#   export STEPS="30000"
#   export SAVE_FREQ="5000"
#   export BATCH_SIZE="16"         # 16 for ACT on 4090 48G, 8 for SmolVLA/pi05
#   bash scripts/ubuntu/cloud_train_fast.sh
set -euo pipefail

: "${HF_TOKEN:?Please export HF_TOKEN=hf_xxx before running}"
DATASET_REPO="${DATASET_REPO:-iMakerLab/so101_pick_wangzai}"
POLICY="${POLICY:-act}"
STEPS="${STEPS:-30000}"
SAVE_FREQ="${SAVE_FREQ:-5000}"
BATCH_SIZE="${BATCH_SIZE:-16}"
NUM_WORKERS="${NUM_WORKERS:-4}"
HF_ORG="${HF_ORG:-iMakerLab}"
JOB_NAME="${JOB_NAME:-${POLICY}_so101_wangzai_${STEPS}}"
OUTPUT_REPO="${OUTPUT_REPO:-${HF_ORG}/${JOB_NAME}}"
OUT_DIR="outputs/train/${JOB_NAME}"

export HF_HUB_ENABLE_HF_TRANSFER=1
export PYTHONUNBUFFERED=1

echo "============================================================"
echo " TUST-iMaker Fast Cloud Trainer"
echo " Dataset : ${DATASET_REPO}"
echo " Policy  : ${POLICY} | Steps: ${STEPS} | Save every: ${SAVE_FREQ}"
echo " Output  : https://huggingface.co/${OUTPUT_REPO}"
echo "============================================================"

# 1. Install uv (10x faster than pip)
if ! command -v uv >/dev/null 2>&1; then
  curl -LsSf https://astral.sh/uv/install.sh | sh
  export PATH="$HOME/.local/bin:$PATH"
fi

# 2. Create fast Python 3.12 venv on local SSD
VENV_DIR="${VENV_DIR:-$HOME/.venvs/lerobot_cloud}"
if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
  uv venv "${VENV_DIR}" --python 3.12
fi
PY="${VENV_DIR}/bin/python"

# 3. Install lerobot + required extras (uses pre-built wheels, ~1-2 min)
EXTRAS=""
if [[ "${POLICY}" == "smolvla" ]]; then
  EXTRAS="[smolvla]"
elif [[ "${POLICY}" == "pi05" || "${POLICY}" == "pi0" ]]; then
  EXTRAS="[pi]"
fi

if ! "${PY}" -c "import lerobot, datasets, transformers" >/dev/null 2>&1; then
  UV_EXTRAS="dataset,training"
  if [[ "${POLICY}" == "smolvla" ]]; then
    UV_EXTRAS="${UV_EXTRAS},smolvla"
  elif [[ "${POLICY}" == "pi05" || "${POLICY}" == "pi0" ]]; then
    UV_EXTRAS="${UV_EXTRAS},pi"
  fi
  uv pip install --python "${PY}" "lerobot[${UV_EXTRAS}]" hf-transfer pyarrow
fi

# 4. Login to HuggingFace
"${PY}" -c "from huggingface_hub import login; login(token='${HF_TOKEN}', add_to_git_credential=False)"

# 5. Launch training & save train.log for Tab 7 Loss curve (lerobot-train requires OUT_DIR not to exist beforehand)
LOG_TMP="${OUT_DIR}_train.log"
rm -rf "${OUT_DIR}" "${LOG_TMP}"
TRAIN_ARGS=(
  --dataset.repo_id="${DATASET_REPO}"
  --dataset.video_backend=pyav
  --policy.device=cuda
  --policy.repo_id="${OUTPUT_REPO}"
  --policy.push_to_hub=true
  --output_dir="${OUT_DIR}"
  --job_name="${JOB_NAME}"
  --batch_size="${BATCH_SIZE}"
  --steps="${STEPS}"
  --save_freq="${SAVE_FREQ}"
  --log_freq=200
  --num_workers="${NUM_WORKERS}"
)

if [[ "${POLICY}" == "smolvla" ]]; then
  TRAIN_ARGS=(
    --config_path=configs/train/smolvla_so101_cloud.yaml
    "${TRAIN_ARGS[@]}"
  )
elif [[ "${POLICY}" == "pi05" ]]; then
  TRAIN_ARGS+=(--policy.path=lerobot/pi05_base)
else
  TRAIN_ARGS+=(--policy.type="${POLICY}")
fi

"${VENV_DIR}/bin/lerobot-train" \
  "${TRAIN_ARGS[@]}" \
  2>&1 | tee "${LOG_TMP}"

cp "${LOG_TMP}" "${OUT_DIR}/train.log"

# 6. Upload train.log & all intermediate checkpoints (005000..030000) to HF so you can pick the best one
"${PY}" - <<PY
from huggingface_hub import HfApi
api = HfApi()
api.create_repo(repo_id="${OUTPUT_REPO}", repo_type="model", exist_ok=True)
api.upload_file(
    path_or_fileobj="${OUT_DIR}/train.log",
    path_in_repo="train.log",
    repo_id="${OUTPUT_REPO}",
    repo_type="model",
    commit_message="Upload train.log for Loss curve analysis",
)
api.upload_folder(
    folder_path="${OUT_DIR}/checkpoints",
    path_in_repo="checkpoints",
    repo_id="${OUTPUT_REPO}",
    repo_type="model",
    commit_message="Upload all checkpoints (every ${SAVE_FREQ} steps)",
)
print("ALL CHECKPOINTS & TRAIN.LOG UPLOADED -> https://huggingface.co/${OUTPUT_REPO}")
PY

echo "DONE! You can now stop/destroy the cloud GPU instance to stop billing."
