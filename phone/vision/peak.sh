#!/data/data/com.termux/files/usr/bin/sh
# Force vision on with each model for 20 s and report what the live demo achieves.
# Usage: peak.sh <label>
B=http://127.0.0.1:8080
curl -s "$B/set?gate=on" >/dev/null
for m in ssd yolov8n; do
  curl -s "$B/set?model=$m" >/dev/null
  sleep 20
  curl -s $B/status | python3 -c "
import json, sys
s = json.load(sys.stdin)
print(f\"$1 {s['model']:8s} detections/s {s['det_fps']:5.1f}  ms/detection {s['det_ms']:5.0f}  camera FPS {s['cam_fps']:4.1f}  CPU {s['cpu']:4.0f}%  free RAM {s['mem_mb']} MB  temp {s['temp_c']}\")"
done
curl -s "$B/set?gate=auto" >/dev/null
curl -s "$B/set?model=ssd" >/dev/null
