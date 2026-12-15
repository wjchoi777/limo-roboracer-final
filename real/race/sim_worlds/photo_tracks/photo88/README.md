# photo88 — 사진 기반 8×8 m 모의 시험 트랙

Codex가 시험장 사진을 보고 그린 트랙 그림(`source_plot.png`)에서 만든 지도·월드·경로다. 실제 공식 맵이 아니다.

- 랩 19.81 m(전역 경로), 시계방향, 통로 폭 최소 1.07 m · 중앙값 2.0 m
- 전역 경로: `precompute_real.py` PASS, 최대 곡률 1.73 1/m(완화 한계 1.8 사용), 차체 여유 0.25 m
- 지도 좌표: 왼쪽 출발선이 원점(0, 0, 0), 진행 방향 +x. Gazebo 월드는 y 로 +1.0 m 이동(gen_tight_track 규칙과 같음)
- 출발선 2곳과 예시 콘 위치(지도 좌표): `track_info.json`
- 벽: 높이 0.30 m 상자 체인(`photo88.world`)

사용: 이 폴더의 파일을 `real/race/maps/photo88/` 로 복사하고, 월드는 `photo88.world` 를 쓴다.

재생성:

    cd real/race/sim_worlds
    python3 gen_photo_track.py --image photo_tracks/photo88/source_plot.png --map-name photo88 \
        --exclude 494 543 862 704
    cd .. && python3 precompute_real.py --map-name photo88 --model PRO --sim --yes
