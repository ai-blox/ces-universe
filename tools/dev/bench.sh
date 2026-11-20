# usage: bench.sh "<extra args>"
S="$(cd "$(dirname "$0")" && pwd)"
sshpass -p AxeRoot2025 ssh root@192.168.7.137 "docker exec c50ad220ab59 pkill -INT -f pose_json; sleep 3; docker exec c50ad220ab59 pkill -9 -f pose_json; docker exec -d c50ad220ab59 bash -c 'cd /home/ubuntu/voyager-sdk; source venv/bin/activate; timeout -s INT 300 python pose_json_stream.py $1 --sources usb:2:640x480@30 usb:0:640x480@30 > /tmp/out.jsonl 2>/tmp/err.log'"
sleep 3
for k in $(seq 1 60); do n=$(curl -s -m 2 http://192.168.7.137:8080/stream/1 | grep -c "^data:"); [ "$n" -gt 0 ] && break; sleep 2; done
sleep 3
python3 $S/latclient.py 10 2
