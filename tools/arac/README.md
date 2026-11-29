# tools/arac — araci tek komutla baslatma (Jetson, Foxy)

Mevcut davranis degismez: yeni dosyalar, hicbir launch/parametreye dokunmaz.

**Bir kere (aracta):** `git pull`, sonra `bash ~/rc_gorkem/RC_Car_Codes/tools/arac/kur.sh`, yeni terminal.
tmux yoksa: `internet && sudo apt install -y tmux`.

**Her seferinde:**
```
ssh arac            # (lab PC'de ~/.ssh/config ve anahtar kuruluysa sifre sormaz)
internet            # sadece internet lazimsa (git pull / apt)
arac mpc            # tum stack sirayla; node ve kayit penceresinde komut YAZILI gelir, Enter'a sen basarsin
arac_durdur         # hepsini kapat
zed_yeniden         # ZED kablosu koptuysa: sadece ZED'i kapat-ac, IMU'yu bekle (digerlerine dokunmaz)
```
Pencereler: 0 kontrol, 1 surucu, 2 zed, 3 pf, 4 ekf, 5 oto, 6 node, 7 kayit. Gecis: Ctrl+b numara. Ctrl+b d = birak
(her sey calismaya devam eder; `arac` ile geri don). Bir parca coktuyse o pencerede yukari ok + Enter.
`EKF_AC=0 arac` T4'u (rc_localization EKF + monitor) acmaz; paper node kendi EKF'ini icinde koşturur.

Fonksiyonlar (her terminalde): `kontrol` (topic Hz + batarya), `kontrolcu pp|mpc|irl|xqc|sac [ek arg]`
(pf_mode:=scan_sync ve input log hep ekli; or. `kontrolcu xqc speed_limit_mps:=1.0`), `kaydet ISIM`
(/scan dahil, best_effort QoS; Ctrl+C ile durunca /scan, /sensors/core, /paper/telemetry, PF, IMU sayilarini kontrol eder).
