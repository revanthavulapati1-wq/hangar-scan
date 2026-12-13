# Deploying the simulation link (Hugging Face Space)

The Space contains only `deploy/hf_space/Dockerfile` and `deploy/hf_space/README.md`.
At build time it clones this private GitHub repo with a read-only token, so the code is not public.

1. GitHub → Settings → Developer settings → Personal access tokens → Fine-grained tokens → Generate new token
   * Repository access: Only select repositories → `hangar-scan`
   * Permissions → Repository permissions → Contents: **Read-only**
   * Copy the token (starts with `github_pat_`).
2. Hugging Face → your Space `hangar-scan-sim` → Settings → Variables and secrets → **New secret**
   * Name: `GH_TOKEN`, Value: the token.
3. Space → Files → upload `deploy/hf_space/Dockerfile` and `deploy/hf_space/README.md` (replace the existing README).
4. Space → Settings → Space hardware → **CPU upgrade** (8 vCPU, 32 GB). Sleep time: **Don't sleep** during judging.
5. After each code change on GitHub: Space → Settings → **Factory rebuild**.
