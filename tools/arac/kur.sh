#!/usr/bin/env bash
# Aracta BIR KERE calistir: bash ~/rc_gorkem/RC_Car_Codes/tools/arac/kur.sh
# ~/.bashrc'ye arac_fonksiyonlari.sh'yi ekler (internet, arac, arac_durdur, kontrol, kontrolcu, kaydet).
set -e
F="$HOME/rc_gorkem/RC_Car_Codes/tools/arac/arac_fonksiyonlari.sh"
[ -f "$F" ] || { echo "$F yok: once git pull"; exit 1; }
if ! grep -q 'tools/arac/arac_fonksiyonlari.sh' ~/.bashrc; then
  printf '\n# RC arac kisayollari (tools/arac/kur.sh)\n[ -f "%s" ] && source "%s"\n' "$F" "$F" >> ~/.bashrc
  echo "~/.bashrc'ye eklendi"
else
  echo "~/.bashrc'de zaten var"
fi
printf '/scan:\n  reliability: best_effort\n  history: keep_last\n  depth: 10\n' > ~/scan_qos.yaml
mkdir -p ~/paper_logs ~/paper_bags
command -v tmux >/dev/null && echo "tmux var" || echo "tmux YOK: internet && sudo apt install -y tmux"
grep -q "alias ws=" ~/.bashrc && echo "ws alias'i var" || echo "UYARI: ~/.bashrc'de 'ws' alias'i bulunamadi (ZED penceresi onu kullaniyor)"
echo "Bitti. Yeni terminal ac ya da: source ~/.bashrc"
