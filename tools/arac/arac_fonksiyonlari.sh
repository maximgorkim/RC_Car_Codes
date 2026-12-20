# Aracta (Jetson, Foxy) her terminalde kullanilan kisayollar. ~/.bashrc bunu source eder (kur.sh ekler).
# Burada hicbir sey otomatik calismaz; sadece fonksiyon ve alias tanimlar.
#   internet            : race_car hotspot otomatik baglanmasini kapat + "eduroam 1"e baglan (sudo sifresi sorar)
#   arac [yontem]       : tum stack'i tek tmux oturumunda sirayla ac (arac_baslat.sh)
#   arac_durdur         : her seyi sondan basa Ctrl+C ile kapat
#   zed_yeniden         : SADECE ZED'i kapat-ac (kablo kopunca), IMU gelene kadar bekler
#   kontrol             : topic frekanslarini bir kez yazdir
#   kontrolcu Y [hiz] [arg..] : paper_controllers node'u (Y = pp | pp_tuned | mpc | irl | xqc | sac), pf_mode:=scan_sync + input log
#                       kontrolcu mpc 3 [a_lat]: sabit hedef hiz 3, v_max 3, viraj a_lat_max (vars. 3.0); PP'de max_speed de
#   kaydet ISIM         : bag kaydi (/scan dahil, best_effort QoS); Ctrl+C ile durunca kayit_kontrol
#   kayit_kontrol BAG   : kosu tipine gore (MPC / paper / joystick) gerekli topic sayisi + frekansi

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
  # yol latched yayinlanir (Hz olcmez): yayinci sayisina bak. 15 Aralik'ta 3 kosu /path olmadan kaydedildi.
  local yp; yp=$(ros2 topic info /path 2>/dev/null | grep -o 'Publisher count: [0-9]*' | awk '{print $3}')
  if [ "${yp:-0}" -gt 0 ]; then echo "/path yayinci: $yp (OK)"; else echo "!!! /path YAYINCISI YOK: T5 (yol) acik mi? MPC bu halde SURMEZ."; fi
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
  local y=${1:?"yontem: pp | pp_tuned | mpc | irl | xqc | sac  [hiz m/s] [a_lat m/s2]"}; shift
  local m=() meth hiz="" alat="3.0" pf=() pub_pid="" ppf="params.yaml"
  case "$y" in
    pp|mpc) ;;                                        # model verme (Foxy model:='' kabul etmiyor)
    pp_tuned) ppf=params_tuned.yaml; m=(pp_params_file:=third_party/pure_pursuit/config/params_tuned.yaml) ;;   # SIL'de ayarli PP (29 Kasim)
    irl) m=(model:=irl_from_pp.pcw) ;;
    xqc) m=(model:=xqc_single_DR0_seed4.pcw) ;;
    sac) m=(model:=sac_single_DR0_seed5.pcw) ;;
    *) echo "bilinmeyen yontem: $y"; return 1 ;;
  esac
  # kontrolcu mpc 3 [4]: hiz (m/s) ve istege bagli viraj ivmesi a_lat (m/s^2, varsayilan 3.0). 3,5 da olur.
  local sayi='^[0-9]+([.,][0-9]+)?$'
  if [[ "${1:-}" =~ $sayi ]]; then
    hiz=$(python3 -c "print(float('${1/,/.}'))"); shift
    if [[ "${1:-}" =~ $sayi ]]; then alat=$(python3 -c "print(float('${1/,/.}'))"); shift; fi
  fi
  mkdir -p "$HOME/paper_logs"
  if [ -n "$hiz" ]; then
    # Hiz modu: /target_speed_hiz = SABIT hiz (T5'in egrilige gore hedefi yerine);
    # virajda yavaslatmayi node'un limiti yapar: v <= sqrt(a_lat / egrilik). v_max = hiz.
    # PP/pp_tuned: PP'nin kendi max_speed tavani da hiz yapilir. Paket dosyalarina dokunulmaz.
    local d="$HOME/paper_logs/hiz" share tag
    share=$(ros2 pkg prefix paper_controllers)/share/paper_controllers
    tag="${hiz}_${alat}"
    mkdir -p "$d"
    sed -E "s/^(\s*v_max:\s*)[0-9.]+/\1$hiz/; s/^(\s*a_lat_max:\s*)[0-9.]+/\1$alat/" \
      "$share/third_party/mpc/config/mpc_car.yaml" > "$d/mpc_car_$tag.yaml"
    sed -E "s#^(\s*mpc_params_file:\s*).*#\1\"$d/mpc_car_$tag.yaml\"#; s#^(\s*target_speed_topic:\s*).*#\1\"/target_speed_hiz\"#" \
      "$share/config/paper_controller.yaml" > "$d/paper_controller_$tag.yaml"
    grep -qE "v_max:\s*$hiz\b" "$d/mpc_car_$tag.yaml" && grep -qE "a_lat_max:\s*$alat\b" "$d/mpc_car_$tag.yaml" \
      && grep -q "mpc_car_$tag.yaml" "$d/paper_controller_$tag.yaml" && grep -q "target_speed_hiz" "$d/paper_controller_$tag.yaml" \
      || { echo "HATA: hiz dosyalari olusmadi ($d), node acilmadi."; return 1; }
    pf=(params_file:="$d/paper_controller_$tag.yaml")
    if [ "$y" = pp ] || [ "$y" = pp_tuned ]; then
      sed -E "s/^(\s*max_speed:\s*)[0-9.]+/\1$hiz/" "$share/third_party/pure_pursuit/config/$ppf" > "$d/pp_${ppf%.yaml}_$hiz.yaml"
      grep -qE "max_speed:\s*$hiz\b" "$d/pp_${ppf%.yaml}_$hiz.yaml" || { echo "HATA: PP max_speed yazilamadi."; return 1; }
      m=(pp_params_file:="$d/pp_${ppf%.yaml}_$hiz.yaml")
    fi
    echo ">>> HIZ $hiz m/s (sabit hedef /target_speed_hiz), v_max $hiz, viraj a_lat_max $alat m/s2"
    [ "$y" = irl ] && echo ">>> UYARI: IRL'in kendi hiz limiti 2.0 m/s (kodda sabit), 2'nin ustune cikmaz."
    case "$y" in xqc|sac) echo ">>> UYARI: XQC/SAC v_max=2 ile egitildi; $hiz ile gozlem/aksiyon olcegi degisir (egitim disi)." ;; esac
    ros2 topic pub -r 20 /target_speed_hiz std_msgs/msg/Float64 "{data: $hiz}" > "$d/target_pub.log" 2>&1 &
    pub_pid=$!
    sleep 2
    kill -0 "$pub_pid" 2>/dev/null || { echo "HATA: hedef hiz yayinci acilmadi, log: $d/target_pub.log"; return 1; }
  fi
  echo ">>> Acilista GOR: 'pf_mode: scan_sync', 'input log: ...', 'path: 1491 points ... closed'. Arm: 0 tusu, kisa bas-birak."
  meth=$y; [ "$y" = pp_tuned ] && meth=pp
  [ -n "$pub_pid" ] && trap ':' INT
  ros2 launch paper_controllers paper_controller.launch.py method:="$meth" "${m[@]}" "${pf[@]}" pf_mode:=scan_sync \
    input_log_dir:="$HOME/paper_logs" "$@"
  if [ -n "$pub_pid" ]; then
    trap - INT
    kill "$pub_pid" 2>/dev/null
    echo ">>> hedef hiz yayinci kapatildi."
  fi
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
  [ -f "$HOME/sbg_ws/install/local_setup.bash" ] && source "$HOME/sbg_ws/install/local_setup.bash"   # SBG mesaj tipleri
  trap ':' INT                                          # Ctrl+C kaydi durdursun, fonksiyon kontrole devam etsin
  ros2 bag record "${q[@]}" -o "$d/$isim" \
    /scan /zed2/zed_node/odom /initialpose /pf/pose/odom /localization/odom /localization/pose_with_cov \
    /localization/ekf/debug /localization/twist_with_cov /zed2/zed_node/imu/data /sensors/core \
    /commands/motor/speed /commands/servo/position /target_speed /target_speed_hiz /path /selected_path /joy \
    /paper/state /paper/telemetry /mpc/state /diagnostics /tf /tf_static /rosout \
    /imu/data /sbg/imu_data /sbg/ekf_quat /sbg/status /sbg/utc_time
  trap - INT
  echo "=== $isim kontrol ==="
  kayit_kontrol "$d/$isim"
}

# kayit_kontrol BAG_KLASORU: mesaj sayisi VE frekans (sure boyunca kesilen topic'i de yakalar).
# Kosu tipi bag'den anlasilir: /mpc/state varsa MPC, /paper/telemetry varsa paper, ikisi de yoksa joystick.
# 15 Aralik: eski kontrol /paper/telemetry ve SBG'yi her kosuda istedigi icin HER bag'de TEKRARLA yaziyordu;
# gercek eksikler (/path yok, /localization/odom yok, sensorler yok) bu yuzden gozden kacti.
kayit_kontrol() {
  python3 - "$1" <<'PY'
import re, subprocess, sys
info = subprocess.run(['ros2', 'bag', 'info', sys.argv[1]], capture_output=True, text=True).stdout
m = re.search(r'Duration:\s*([0-9.]+)s', info)
dur = float(m.group(1)) if m else 0.0
cnt = {t: int(n) for t, n in re.findall(r'Topic: (\S+) \| Type: \S+ \| Count: (\d+)', info)}
n = lambda t: cnt.get(t, 0)
# topic, beklenen Hz (0 = sadece >0 olsun), neden
req = [('/scan', 9, 'lidar'), ('/sensors/core', 40, 'VESC'), ('/pf/pose/odom', 8, 'PF'), ('/zed2/zed_node/imu/data', 150, 'ZED IMU')]
mod = 'MPC' if n('/mpc/state') else ('paper' if n('/paper/telemetry') else 'joystick/MPC-surmedi')
if mod == 'MPC':
    req += [('/path', 0, 'yol'), ('/localization/odom', 40, 'EKF (localization:=ekf ise)'), ('/mpc/state', 0, 'MPC durumu')]
if mod == 'paper':
    req += [('/paper/telemetry', 0, 'paper telemetri')]
print('  sure %.1f s, kosu tipi: %s' % (dur, mod))
bad = []
for t, hz, why in req:
    f = n(t) / dur if dur > 0 else 0.0
    ok = n(t) > 0 and (hz == 0 or dur < 3 or f >= 0.8 * hz)
    print('  %-26s %6d  %6.1f Hz %s' % (t, n(t), f, '' if ok else ' <-- EKSIK (%s%s)' % (why, ', beklenen ~%d Hz' % hz if hz else '')))
    if not ok: bad.append(t)
if mod.startswith('joystick') and n('/path') == 0:
    print('  NOT: /path 0 ve /mpc/state 0. MPC kosusu idiyse ARAC SURMEDI: yol yayincisini (T5) kontrol et, TEKRARLA.')
print('  SBG /imu/data %d (%s)' % (n('/imu/data'), 'var' if n('/imu/data') else 'yok, bilgi'))
print('!!! EKSIK: %s -> bu kosuyu TEKRARLA.' % ' '.join(bad) if bad else 'OK')
PY
}

# SBG Ellipse-N IMU surucusu (200 Hz, /imu/data ENU + /sbg/imu_data cihaz zamanli). Ayar: ~/sbg_ws/sbg_ellipse_n.yaml
sbg() {
  source "$HOME/sbg_ws/install/local_setup.bash"
  ros2 run sbg_driver sbg_device --ros-args --params-file "$HOME/sbg_ws/sbg_ellipse_n.yaml"
}

# Emre wide_speed kontrolculeri. HIZ PROFILI SU AN YAYINLANAN /path'TEN URETILIR (11 Aralik): eski ya da yeni pist, hangisi aciksa.
# Kullanim: wide <mpc|mpcdyn|pp|irl|xqc|sac> <max_speed> [golge] [alat=X] [mu=X] [ekstra launch arg...]
#   wide mpc 1.5          -> kinematik MPC, max_speed 1.5, speed_limit_mps 1.8 (hiz+0.3), surer (joystick 0 = arm)
#   wide mpcdyn 1.5       -> dinamik bisiklet MPC (mpc_wide_final_dynamic.yaml)
#   MPC'de VARSAYILAN a_lat_max 3.0, grip_mu_init 0.3 (zemin mu~0.3). Emre'nin orijinali: alat=4.0 mu=0.6
#   wide xqc 1.0 golge    -> golge mod (komut GONDERMEZ, arm gerekmez)
wide() {
  local m=${1:?"kontrolcu: mpc|mpcdyn|pp|irl|xqc|sac"} v=${2:?"hiz (m/s), or. 1.5"} model="" ek=() ad=$1 alat=3.0 mu=0.3 mpcf=""
  shift 2
  case $m in
    mpc|pp) mpcf=mpc_wide_final.yaml ;;
    mpcdyn) m=mpc; mpcf=mpc_wide_final_dynamic.yaml ;;
    irl) model=irl_wide_s3.pcw ;;
    xqc) model=xqc_wide_s1.pcw ;;
    sac) model=sac_wide_s2.pcw ;;
    *) echo "bilinmeyen kontrolcu: $m"; return 1 ;;
  esac
  if [ "$1" = golge ]; then ek+=(publish_commands:=false require_arming:=false); shift; fi
  local a rest=(); for a in "$@"; do case $a in alat=*) alat=${a#alat=} ;; mu=*) mu=${a#mu=} ;; *) rest+=("$a") ;; esac; done
  local lim; lim=$(python3 -c "print(round($v+0.3,2))") || return 1
  [ -f "$HOME/race_car2_ws/install/setup.bash" ] && source "$HOME/race_car2_ws/install/setup.bash"
  mkdir -p "$HOME/paper_logs"
  python3 "$HOME/race_car2_ws/yoldan_profil.py" || return 1
  if [ "$m" = mpc ]; then
    local src; src="$(ros2 pkg prefix wide_speed_controllers)/share/wide_speed_controllers/third_party/mpc/config/$mpcf"
    local dst="$HOME/race_car2_ws/aktif/${mpcf%.yaml}_alat${alat}_mu${mu}.yaml"
    sed -E -e "s/^(\s*a_lat_max:).*/\1 ${alat}/" -e "s/^(\s*grip_mu_init:).*/\1 ${mu}/" "$src" > "$dst" || return 1
    grep -q "a_lat_max: ${alat}$" "$dst" && grep -q "grip_mu_init: ${mu}$" "$dst" || { echo "HATA: a_lat_max/grip_mu_init yazilamadi ($dst)"; return 1; }
    ek+=(mpc_params_file:="$dst")
    echo ">>> MPC dosyasi $mpcf, a_lat_max $alat, grip_mu_init $mu"
  fi
  echo ">>> $ad  max_speed $v  speed_limit_mps $lim  ${model:+model $model }${ek[*]}"
  echo ">>> Acilista GOR: pf_mode: scan_sync ve path: N points (ustteki ile ayni). Arm: 0 tusu kisa bas-birak. Kayit: kaydet ws_${ad}_${v//./}"
  ros2 launch wide_speed_controllers wide_speed.launch.py method:="$m" ${model:+model:=$model} \
    max_speed:="$v" speed_limit_mps:="$lim" pf_mode:=scan_sync input_log_dir:="$HOME/paper_logs" \
    params_file:="$HOME/race_car2_ws/aktif/aktif_wide.yaml" \
    speed_profile_file:="$HOME/race_car2_ws/aktif/aktif_profil.csv" \
    "${ek[@]}" "${rest[@]}"
}
