#!/usr/bin/env bash
# Araci tek komutla ac: tek bir tmux oturumunda (adi "arac") her parca kendi penceresinde, sirayla.
# Bir parcanin verisi gelmeden sonrakine gecmez. SSH koparsa hicbir sey kapanmaz: tekrar baglan, `arac` yaz.
#   arac                -> stack'i ac (ya da aciksa oturuma geri don)
#   arac durdur         -> her seyi sondan basa Ctrl+C ile kapat
#   arac zed            -> SADECE ZED'i kapat-ac (kablo kopunca), IMU gelene kadar bekler
#   EKF_AC=0 arac       -> T4 (rc_localization EKF + monitor) acilmasin
# Kontrolcu node'u ve bag kaydi OTOMATIK CALISMAZ: "node" ve "kayit" pencerelerinde komut yazili gelir,
# Enter'a sen basarsin. tmux: Ctrl+b sonra pencere numarasi; Ctrl+b d = oturumu birak (her sey calismaya devam eder).
set -u
S=arac
ARAC_DIR=${ARAC_DIR:-$HOME/rc_gorkem/RC_Car_Codes}
F="$ARAC_DIR/tools/arac/arac_fonksiyonlari.sh"
SRC="source $F && arac_source"

command -v tmux >/dev/null || { echo "tmux yok. Once: internet && sudo apt install -y tmux"; exit 1; }

ZED_CMD="cd ~/zed-ros2-wrapper && ws && ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2"

# bekle TOPIC [sure_s]: veri gelene kadar bekle (ros2 topic hz ile)
bekle() {
  local t=$1 lim=${2:-40} n=0 r
  printf '  %-28s bekleniyor ' "$t"
  while [ $n -lt "$lim" ]; do
    r=$(timeout 4 ros2 topic hz "$t" 2>/dev/null | grep -m1 -o 'average rate: [0-9.]*' | awk '{print $3}')
    if [ -n "$r" ]; then echo " OK ($r Hz)"; return 0; fi
    printf '.'; n=$((n + 4))
  done
  echo " GELMEDI (${lim} s). Ilgili pencereye bak (tmux attach -t $S)."
  return 1
}

if [ "${1:-}" = zed ]; then   # sadece ZED'i kapat-ac (kablo kopunca); digerlerine dokunmaz
  tmux has-session -t $S 2>/dev/null || { echo "arac oturumu yok"; exit 1; }
  # shellcheck disable=SC1090
  set +u; source "$F" && arac_source; set -u
  echo "ZED kapatiliyor..."
  tmux send-keys -t "$S:zed" C-c
  for i in $(seq 1 20); do
    pgrep -f 'zed_wrapper|zed_camera.launch' >/dev/null || break
    [ "$i" = 10 ] && tmux send-keys -t "$S:zed" C-c   # 5 s sonra bir Ctrl+C daha
    sleep 0.5
  done
  if pgrep -f 'zed_wrapper|zed_camera.launch' >/dev/null; then
    echo "ZED 10 s'de kapanmadi, zorla kapatiliyor"; pkill -INT -f 'zed_camera.launch'; sleep 2; pkill -9 -f 'zed_wrapper'; sleep 1
  fi
  echo "ZED aciliyor..."
  tmux send-keys -t "$S:zed" "$ZED_CMD" Enter
  if bekle /zed2/zed_node/imu/data 60; then
    echo "ZED geri geldi. Node watchdog'la disarm olduysa: RViz'de PF dogru mu bak, sonra joystick 0 ile tekrar arm."
  else
    echo "IMU gelmedi: kabloyu kontrol et, sonra tekrar 'zed_yeniden'."
  fi
  exit 0
fi

if [ "${1:-}" = durdur ]; then
  tmux has-session -t $S 2>/dev/null || { echo "oturum yok"; exit 0; }
  for w in node kayit oto ekf pf zed surucu; do
    tmux send-keys -t "$S:$w" C-c 2>/dev/null
    sleep 2
  done
  sleep 2
  tmux kill-session -t $S
  echo "kapatildi"
  exit 0
fi

if tmux has-session -t $S 2>/dev/null; then
  echo "oturum zaten acik, baglaniyorum (Ctrl+b d ile birak)"
  exec tmux attach -t $S
fi

# pencere ac, ortam kur, komutu yaz; $3=1 ise Enter'a da bas
win() {
  tmux new-window -d -t $S -n "$1"
  tmux send-keys -t "$S:$1" "$SRC" Enter
  [ -n "$2" ] && tmux send-keys -t "$S:$1" "$2"
  [ "${3:-0}" = 1 ] && tmux send-keys -t "$S:$1" Enter
}


# shellcheck disable=SC1090
set +u; source "$F" && arac_source; set -u
mkdir -p "$HOME/paper_logs" "$HOME/paper_bags"

tmux new-session -d -s $S -n kontrol
tmux send-keys -t "$S:kontrol" "$SRC" Enter

echo "[1/5] suruculer (lidar, VESC, joystick)"
win surucu "ros2 launch race_car_launcher drivers.launch.py" 1
bekle /scan; bekle /sensors/core

echo "[2/5] ZED"
tmux new-window -d -t $S -n zed
tmux send-keys -t "$S:zed" "$ZED_CMD" Enter
bekle /zed2/zed_node/imu/data 60

echo "[3/5] PF (scan_sync + proportional)"
win pf "ros2 launch particle_filter localize_launch.py scan_sync:=true motion_noise:=proportional" 1
bekle /pf/pose/odom 30

if [ "${EKF_AC:-1}" = 1 ]; then
  echo "[4/5] EKF + monitor (izleme/kayit icin)"
  win ekf "ros2 launch rc_localization ekf_localization.launch.py publish_tf:=false pose_stamp_offset:=0.0 monitor:=true" 1
  bekle /localization/odom 30
else
  echo "[4/5] EKF atlandi (EKF_AC=0)"
fi

echo "[5/5] autonomous (/path, /target_speed)"
tmux new-window -d -t $S -n oto
tmux send-keys -t "$S:oto" "cd $ARAC_DIR && source install/setup.bash && ros2 launch race_car_launcher autonomous.launch.py" Enter   # cd sart (yol CSV goreli); sadece rc_gorkem
bekle /target_speed 30

# hazir ama calismayan komutlar: yontemi/ismi degistir, Enter'a sen bas
win node "kontrolcu ${1:-mpc}"
win kayit "kaydet b1_${1:-mpc}"
tmux send-keys -t "$S:kontrol" "clear; kontrol" Enter

cat <<EOF

Hazir. Simdi:
  1) Kendi PC'nde RViz -> 2D Pose Estimate, tarama duvarlara otursun.
  2) Ctrl+b 7 (kayit)  -> ismi duzelt, Enter.     Ctrl+b 6 (node) -> yontemi/limiti duzelt, Enter.
  3) Arm: joystick 0, kisa bas-birak.
Pencereler: 0 kontrol, 1 surucu, 2 zed, 3 pf, 4 ekf, 5 oto, 6 node, 7 kayit.  Ctrl+b d = birak.  Kapatmak: arac_durdur
ZED koptuysa: Ctrl+b 0 (kontrol penceresi) -> zed_yeniden
EOF
sleep 2
exec tmux attach -t $S
