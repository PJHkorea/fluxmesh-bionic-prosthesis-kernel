%%bash
# End-to-End Patient-Specific sEMG ROM -> 5-Finger Hand Port Verification
python3 -c '
import random
rng = random.Random(7)
with open("sim_patient.csv", "w") as f:
    for _ in range(100):
        f.write("0," + ",".join(f"{0.25 + rng.uniform(-0.02, 0.02):.4f}" for _ in range(32)) + "\n")
    for m, act_range in [(1, range(0, 12)), (2, range(16, 24)), (3, range(24, 32))]:
        for _ in range(100):
            vals = [(12.8 if ch in act_range else 0.3) + rng.uniform(-0.2, 0.2) for ch in range(32)]
            f.write(f"{m}," + ",".join(f"{v:.4f}" for v in vals) + "\n")
'

python3 calib_capture.py --csv sim_patient.csv --out emg_patient_rom.h

gcc -O3 -std=c11 -Wall -Wextra -I. -Iascending -Ibridge -Idescending \
  -DHOST_SIL_TEST -DUSE_PATIENT_EMG_ROM multi_finger_hand_port.c -lm -o hand_patient_sil && ./hand_patient_sil
