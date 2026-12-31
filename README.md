```text
fluxmesh-bionic-prosthesis-kernel/
├── include/
│   ├── fluxmesh_hybrid_test_core.h       # (from BCI repo) 32ch sEMG 2D 공간 우회
│   ├── fluxmesh_emg_intent_mapper.h      # [신규] 순수 C 시너지 매핑 & 캘리브레이션
│   ├── fluxmesh_spinal_direct_bridge.h   # (from BCI repo) 25B 핑퐁 버퍼 + CRC8 격리
│   ├── fluxmesh_3d_core.h                # (from Physical AI repo) 3D 곡면 촉각 우회
│   └── fluxmesh_slip_torque.h            # (from Physical AI repo) 1kHz 미끄러짐 토크 보상
├── verify/
│   ├── fluxmesh_emg_intent_mapper_verify.c
│   └── fluxmesh_prosthesis_e2e_demo.c    # sEMG 입력 -> 의도 매핑 -> 촉각 슬립 보상 E2E 데모
└── README.md
```
