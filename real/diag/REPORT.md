# Real-vehicle tooling - build report

Updated as each step finished, so a stop in the middle still leaves results.

- date: 2026-11-05
- tag created before any change: `midterm-final` at `075b068` (pushed)
- branch: `main` (`local-backup-1105` untouched, `complete/` untouched)

## status

| step | state |
|---|---|
| `midterm-final` tag | done |
| base image architecture check | done - arm64 |
| docker/ (Dockerfile, build_push.sh, run_robot.sh) | done |
| image build + push | done - `wj7777/limo_race:latest`, 1.74 GB |
| real/config defaults | done |
| real/diag scripts | done |
| sim verification in `limo_gazebo_humble` | pending |
| final commit + push | pending |

## 1. files

(filled in at the end)

## 2. simulator results

(filled in at the end)

## 3. image

- base `yspark98/limo1_humble`: single-manifest **linux/arm64**, so the build went ahead
- built `wj7777/limo_race:latest`: **arm64/linux, 1 738 335 688 bytes (1.74 GB)**
- push: **succeeded** (digest `sha256:3bcbf35f...`)
- the Docker Hub repository has to be flipped to public once in the web UI; the
  CLI cannot set repository visibility

## 4. unverified on the real robot

(filled in at the end)

## 5. skipped steps

(filled in at the end)

## 6. judgement calls

(filled in at the end)
