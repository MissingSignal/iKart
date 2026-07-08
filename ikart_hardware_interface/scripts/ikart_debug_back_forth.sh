#!/usr/bin/env bash
set -euo pipefail

TOPIC="/cmd_vel"
SPEED="0.20"
SEGMENT_DURATION="2.0"
PAUSE_DURATION="0.8"
CYCLES="4"
RATE_HZ="20"

usage() {
  cat <<'EOF'
Uso:
  ikart_debug_back_forth.sh [opzioni]

Opzioni:
  -t, --topic TOPIC          Topic cmd_vel (default: /cmd_vel)
  -s, --speed MPS            Velocita lineare in m/s (default: 0.20)
  -d, --duration SEC         Durata di ogni tratto avanti/indietro (default: 2.0)
  -p, --pause SEC            Pausa tra i tratti (default: 0.8)
  -c, --cycles N             Numero cicli avanti+indietro (default: 4)
  -r, --rate HZ              Frequenza pubblicazione Twist (default: 20)
  -h, --help                 Mostra questo aiuto

Esempio:
  ./ikart_debug_back_forth.sh -s 0.15 -d 1.5 -c 6
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -t|--topic)
      TOPIC="$2"
      shift 2
      ;;
    -s|--speed)
      SPEED="$2"
      shift 2
      ;;
    -d|--duration)
      SEGMENT_DURATION="$2"
      shift 2
      ;;
    -p|--pause)
      PAUSE_DURATION="$2"
      shift 2
      ;;
    -c|--cycles)
      CYCLES="$2"
      shift 2
      ;;
    -r|--rate)
      RATE_HZ="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Argomento non riconosciuto: $1" >&2
      usage
      exit 1
      ;;
  esac
done

if ! command -v ros2 >/dev/null 2>&1; then
  echo "Errore: comando ros2 non trovato. Hai fatto source dell'ambiente ROS 2?" >&2
  exit 1
fi

# Invia sempre uno stop quando lo script termina o viene interrotto.
stop_robot() {
  ros2 topic pub --once "$TOPIC" geometry_msgs/msg/Twist \
    "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    >/dev/null 2>&1 || true
}
trap stop_robot EXIT INT TERM

if ros2 topic info "$TOPIC" >/tmp/ikart_topic_info.$$ 2>/dev/null; then
  if ! grep -qi "geometry_msgs/msg/Twist" /tmp/ikart_topic_info.$$; then
    echo "Attenzione: il topic $TOPIC non risulta di tipo geometry_msgs/msg/Twist." >&2
  fi
  rm -f /tmp/ikart_topic_info.$$
else
  echo "Attenzione: topic $TOPIC non disponibile. Verifica che il controller sia avviato." >&2
fi

echo "Debug iKart avanti/indietro"
echo "- topic: $TOPIC"
echo "- speed: $SPEED m/s"
echo "- durata tratto: $SEGMENT_DURATION s"
echo "- pausa: $PAUSE_DURATION s"
echo "- cicli: $CYCLES"
echo "- rate pub: $RATE_HZ Hz"

echo "Invio stop iniziale..."
stop_robot
sleep 0.2

for ((i=1; i<=CYCLES; i++)); do
  echo "[Ciclo $i/$CYCLES] Avanti"
  timeout "${SEGMENT_DURATION}s" \
    ros2 topic pub -r "$RATE_HZ" "$TOPIC" geometry_msgs/msg/Twist \
    "{linear: {x: $SPEED, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    >/dev/null 2>&1 || true

  stop_robot
  sleep "$PAUSE_DURATION"

  echo "[Ciclo $i/$CYCLES] Indietro"
  timeout "${SEGMENT_DURATION}s" \
    ros2 topic pub -r "$RATE_HZ" "$TOPIC" geometry_msgs/msg/Twist \
    "{linear: {x: -$SPEED, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" \
    >/dev/null 2>&1 || true

  stop_robot
  sleep "$PAUSE_DURATION"
done

echo "Sequenza completata. Robot fermato."
