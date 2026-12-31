```text
fluxmesh-bionic-prosthesis-kernel/
├── ascending/                         # [상행] sEMG 생체신호 정제 & 의도 매핑
│   ├── fluxmesh_hybrid_test_core.h    # (원본 유지) 32ch sEMG 결함 격리 & 2D 우회
│   └── fluxmesh_emg_intent_mapper.h   # (신규) L1 정규화 시너지 매퍼 & 데드존 게이트
│
├── bridge/                            # [경계] 상행 ↔ 하행 락프리 격리 브릿지
│   └── fluxmesh_intent_bridge.h       # (수정 적용) EmgIntentOutput 전송용 25B 핑퐁 + CRC8
│
├── descending/                        # [하행] 3D 촉각 반사 & 파지 토크 제어
│   ├── fluxmesh_3d_core.h             # (원본 유지) 3D 곡면 촉각 접선 외적 우회
│   └── fluxmesh_slip_torque.h         # (원본 유지) 1kHz 초기 미끄러짐 토크 보상기
│
└── examples/
    ├── zero_copy_bridge.cpp           # (원본 유지) 시뮬레이션/VLA 연동 FFI
    └── bionic_prosthesis_e2e_demo.c   # (신규) 상행 -> 브릿지 -> 하행 통합 E2E 데모

```
