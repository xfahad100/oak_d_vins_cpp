"""HTTP/MJPEG regression for the preserved preview (no camera required)."""
import subprocess
import urllib.request
import sys
process=subprocess.Popen(sys.argv[1:],stdout=subprocess.PIPE,text=True)
try:
    assert process.stdout.readline().strip()=='ready'
    with urllib.request.urlopen('http://127.0.0.1:18080/',timeout=2) as response:
        assert response.status==200 and b'/stream' in response.read()
    with urllib.request.urlopen('http://127.0.0.1:18080/stream',timeout=2) as response:
        assert 'multipart/x-mixed-replace' in response.headers['Content-Type']
        data=response.read(1000)
        assert b'--frame' in data and b'Content-Type: image/jpeg' in data and b'\xff\xd8' in data
    assert process.wait(timeout=5)==0
    print('PASS: preview HTTP page, MJPEG frames, JPEG signature, client disconnect, bounded shutdown')
finally:
    if process.poll() is None:process.terminate();process.wait(timeout=3)
