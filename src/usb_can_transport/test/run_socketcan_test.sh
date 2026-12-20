#!/usr/bin/env bash
set -eu
# Arguments: compiled bridge_mock, compiled client test, optional physical card.
bridge_binary=$(realpath "$1")
client_binary=$(realpath "$2")
card=${3:-usb_fdcan}
interface="bngut$$"
test_dir=$(mktemp -d /tmp/bngu-can-test.XXXXXX)
bridge_pid=''
client_pid=''
cleanup() {
  if [ -n "$bridge_pid" ]; then kill -TERM "$bridge_pid" 2>/dev/null || true; wait "$bridge_pid" 2>/dev/null || true; fi
  if [ -n "$client_pid" ]; then
    kill -CONT "$client_pid" 2>/dev/null || true
    kill -TERM "$client_pid" 2>/dev/null || true
    wait "$client_pid" 2>/dev/null || true
  fi
  sudo -n ip link delete dev "$interface" 2>/dev/null || true
}
trap cleanup EXIT
# A loopback/non-vcan device must be rejected before opening USB.
if "$bridge_binary" --card "$card" lo 0x120:latest:100 >"$test_dir/reject.log" 2>&1; then
  echo 'FAIL: bridge accepted a non-vcan device'; exit 1
fi
grep -q 'requires a vcan device' "$test_dir/reject.log"
sudo -n ip link add dev "$interface" type vcan
sudo -n ip link set dev "$interface" up
"$bridge_binary" --card "$card" "$interface" 0x120:latest:100 >"$test_dir/bridge.log" 2>&1 &
bridge_pid=$!
sleep .1
if "$bridge_binary" --card "$card" "$interface" 0x120:latest:100 >"$test_dir/duplicate.log" 2>&1; then
  echo 'FAIL: duplicate bridge accepted'; exit 1
fi
grep -q 'already running' "$test_dir/duplicate.log"
"$client_binary" "$interface" >"$test_dir/client.log" 2>&1 &
client_pid=$!
for ((i=0; i<150; ++i)); do
  if grep -q READY_FOR_BRIDGE_STOP "$test_dir/client.log"; then break; fi
  if ! kill -0 "$client_pid" 2>/dev/null; then break; fi
  sleep .1
done
# Simulate a descheduled client and allow old health responses to age out.
kill -STOP "$client_pid" 2>/dev/null || true
sleep .4
kill -TERM "$bridge_pid" 2>/dev/null || true
wait "$bridge_pid"
bridge_pid=''
sleep .4
kill -CONT "$client_pid" 2>/dev/null || true
result=0
wait "$client_pid" || result=$?
client_pid=''
cat "$test_dir/client.log" "$test_dir/bridge.log"
echo "Card: $card; test logs: $test_dir"
exit "$result"
