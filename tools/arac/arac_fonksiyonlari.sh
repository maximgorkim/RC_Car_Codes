# Aracta (Jetson, Foxy) her terminalde kullanilan kisayollar. ~/.bashrc bunu source eder (kur.sh ekler).
# Burada hicbir sey otomatik calismaz; sadece fonksiyon ve alias tanimlar.
#   internet            : race_car hotspot otomatik baglanmasini kapat + "eduroam 1"e baglan (sudo sifresi sorar)
#   arac [yontem]       : tum stack'i tek tmux oturumunda sirayla ac (arac_baslat.sh)
#   arac_durdur         : her seyi sondan basa Ctrl+C ile kapat
#   zed_yeniden         : SADECE ZED'i kapat-ac (kablo kopunca), IMU gelene kadar bekler
#   kontrol             : topic frekanslarini bir kez yazdir
#   kontrolcu Y [arg..] : paper_controllers node'u (Y = pp | pp_tuned | mpc | irl | xqc | sac), pf_mode:=scan_sync + input log
#   kaydet ISIM         : bag kaydi (/scan dahil, best_effort QoS); Ctrl+C ile durunca mesaj sayilarini kontrol eder

ARAC_DIR=${ARAC_DIR:-$HOME/rc_gorkem/RC_Car_Codes}
ARAC_TOOLS="$ARAC_DIR/tools/arac"

alias internet='sudo nmcli connection modify race_car connection.autoconnect no && sudo nmcli connection up "eduroam 1"'
alias arac='bash "$ARAC_TOOLS/arac_baslat.sh"'
alias arac_durdur='bash "$ARAC_TOOLS/arac_baslat.sh" durdur'
alias zed_yeniden='bash "$ARAC_TOOLS/arac_baslat.sh" zed'

arac_source() {   # arac stack'i + paper_ws
  source "$ARAC_DIR/install/setup.bash"
  [ -f "$HOME/paper_ws/install/setup.bash" ] && source "$HOME/paper_ws/install/setup.bash"
}

_hz() {   # _hz TOPIC [sure] -> ortalama frekans ya da "YOK"
  local r
  r=$(timeout "${2:-4}" ros2 topic hz "$1" 2>/dev/null | grep -m1 -o 'average rate: [0-9.]*' | awk '{print $3}')
  echo "${r:-YOK}"
}

kontrol() {
  local t
  printf '%-34s %s\n' TOPIC Hz
  for t in /scan /sensors/core /joy /zed2/zed_node/imu/data /pf/pose/odom /localization/odom /target_speed; do
    printf '%-34s %s\n' "$t" "$(_hz $t)"
  done
  echo "Beklenen: /scan ~9.7, /sensors/core ~50, /joy >0, IMU ~60+, /pf/pose/odom ~9.7, /localization/odom 50, /target_speed >5"
  timeout 5 python3 - <<'PY' 2>/dev/null || echo "batarya: okunamadi (/sensors/core yok)"
import rclpy
from vesc_msgs.msg import VescStateStamped
rclpy.init(); n = rclpy.create_node('arac_volt'); v = []
n.create_subscription(VescStateStamped, '/sensors/core', lambda m: v.append(m.state.voltage_input), 10)
while not v: rclpy.spin_once(n, timeout_sec=0.2)
print('batarya (VESC): %.2f V' % v[0])
PY
}

kontrolcu() {
  local y=${1:?"yontem: pp | pp_tuned | mpc | irl | xqc | sac"}; shift
  local m=() meth
  case "$y" in
    pp|mpc) ;;                                        # model verme (Foxy model:='' kabul etmiyor)
    pp_tuned) m=(pp_params_file:=third_party/pure_pursuit/config/params_tuned.yaml) ;;   # SIL'de ayarli PP (29 Kasim)
    irl) m=(model:=irl_from_pp.pcw) ;;
    xqc) m=(model:=xqc_single_DR0_seed4.pcw) ;;
    sac) m=(model:=sac_single_DR0_seed5.pcw) ;;
    *) echo "bilinmeyen yontem: $y"; return 1 ;;
  esac
  mkdir -p "$HOME/paper_logs"
  echo ">>> Acilista GOR: 'pf_mode: scan_sync', 'input log: ...', 'path: 1491 points ... closed'. Arm: 0 tusu, kisa bas-birak."
  meth=$y; [ "$y" = pp_tuned ] && meth=pp
  ros2 launch paper_controllers paper_controller.launch.py method:="$meth" "${m[@]}" pf_mode:=scan_sync \
    input_log_dir:="$HOME/paper_logs" "$@"
}

kaydet() {
  local isim=${1:?"bag adi, or. b1_pp"} d="$HOME/paper_bags"
  mkdir -p "$d"
  [ -f "$HOME/scan_qos.yaml" ] || printf '/scan:\n  reliability: best_effort\n  history: keep_last\n  depth: 10\n' > "$HOME/scan_qos.yaml"
  if [ -e "$d/$isim" ]; then echo "$d/$isim zaten var, baska isim ver."; return 1; fi
  local q=()
  if ros2 bag record --help 2>/dev/null | grep -q qos-profile-overrides-path; then
    q=(--qos-profile-overrides-path "$HOME/scan_qos.yaml")
  else
    echo "UYARI: bu ros2 bag QoS dosyasini desteklemiyor; /scan sayisini sonda mutlaka kontrol et."
  fi
  trap ':' INT                                          # Ctrl+C kaydi durdursun, fonksiyon kontrole devam etsin
  ros2 bag record "${q[@]}" -o "$d/$isim" \
    /scan /zed2/zed_node/odom /initialpose /pf/pose/odom /localization/odom /localization/pose_with_cov \
    /localization/ekf/debug /localization/twist_with_cov /zed2/zed_node/imu/data /sensors/core \
    /commands/motor/speed /commands/servo/position /target_speed /path /selected_path /joy \
    /paper/state /paper/telemetry /mpc/state /diagnostics /tf /tf_static /rosout
  trap - INT
  echo "=== $isim kontrol ==="
  local info bad=0 t n
  info=$(ros2 bag info "$d/$isim" 2>/dev/null)
  for t in /scan /sensors/core /paper/telemetry /pf/pose/odom /zed2/zed_node/imu/data; do
    n=$(echo "$info" | grep -E "Topic: $t \|" | grep -o 'Count: [0-9]*' | awk '{print $2}')
    printf '  %-26s %s\n' "$t" "${n:-0}"
    [ "${n:-0}" -gt 0 ] || bad=1
  done
  if [ $bad = 1 ]; then echo "!!! Bir topic 0 mesaj: bu kosuyu TEKRARLA."; else echo "OK"; fi
}
