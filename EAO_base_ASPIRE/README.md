# EAO_base_ASPIRE

Structured Dual-Contract, Quantitative Causal Attribution, and Risk-Aware Iterative Skill Repair built on top of ASPIRE (`libero-pro` / long-horizon manipulation).

## Directory Structure

```text
EAO_base_ASPIRE/
├── step0_attribution/     # Step 0: API-grounded AST stage binder, dual-contract schemas, offline attribution benchmark
├── step1_real_eval/       # Step 1: Zero-shot contract synthesis, multimodal LLM/VLM backends, online A/B repair harness
└── step2_long_horizon/    # Step 2: Calibrated long-horizon contracts, quantitative causal responsibility, 6-round campaigns
```

## Environment Variables

No credentials are stored in source code. Configure runtime environment variables before launching remote or live campaigns:

- `DEEPSEEK_API_KEY` / `OPENAI_API_KEY` / `GEMINI_API_KEY`: Multimodal LLM backend API key (when not using `dsh --profile headless` on the ASPIRE host).
- `ASPIRE_SSH_PASSWORD`: Optional SSH password only when using `sync_remote_bundles.py` or `remote_deploy_and_run.py`.
