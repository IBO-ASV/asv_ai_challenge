"""Render replay.jsonl as a portable, offline track and thrust viewer."""
import argparse
import json
from pathlib import Path


def render(source, target):
    frames = []
    rival = []
    goals = set()
    camera = {}
    with source.open() as stream:
        for line in stream:
            row = json.loads(line)
            o = row["observation"]
            thrust = row["action"] if isinstance(row["action"], list) else [0, 0]
            frames.append([o["elapsed"], *(o["gps"] or row["position"]), o["yaw"], *thrust])
            goals.update((p[0],p[1]) for p in o.get("goals", []))
            if "opponent" in row:
                rival.append(row["opponent"]["gps"])
            if "rgb" in o:
                camera.setdefault(int(o["elapsed"]), o["rgb"])
    if not frames:
        raise ValueError("empty replay")
    payload = json.dumps(frames, allow_nan=False).replace("<", "\\u003c")
    layers = json.dumps([rival, sorted(goals), camera], allow_nan=False).replace("<", "\\u003c")
    target.write_text("""<!doctype html><html lang="ja"><meta charset="utf-8">
<title>ASV 航跡リプレイ</title><style>body{font:1rem system-ui;margin:2rem auto;max-width:50rem}
canvas,input{display:block;width:100%}canvas{background:#eaf5f7}output{font-variant-numeric:tabular-nums}</style>
<h1>航跡リプレイ</h1><canvas width="800" height="480"></canvas>
<label>時刻<input type="range" min="0" value="0"></label><output></output>
<canvas id="camera" width="96" height="64" style="display:none;width:288px;image-rendering:pixelated" aria-label="前方カメラ"></canvas>
<script>const f=""" + payload + """, slider=document.querySelector('input'),c=document.querySelector('canvas'),
ctx=c.getContext('2d'),rad=Math.PI/180,project=([lat,lon])=>[(lon-f[0][2])*Math.cos(f[0][1]*rad)*111195,(lat-f[0][1])*111195],
points=f.map(r=>project(r.slice(1,3))),layers=""" + layers + """, rivals=layers[0].map(project), goals=layers[1].map(project);
let xmin=Infinity,xmax=-Infinity,ymin=Infinity,ymax=-Infinity;
for(const [x,y] of [...points,...rivals,...goals]){xmin=Math.min(xmin,x);xmax=Math.max(xmax,x);ymin=Math.min(ymin,y);ymax=Math.max(ymax,y)}
const scale=Math.min(744/Math.max(1,xmax-xmin),424/Math.max(1,ymax-ymin));
function draw(){const n=Number(slider.value);ctx.clearRect(0,0,800,480);ctx.beginPath();
for(let i=0;i<=n;i++){const [x,y]=points[i];ctx.lineTo(28+(x-xmin)*scale,452-(y-ymin)*scale)}
ctx.strokeStyle='#397782';ctx.lineWidth=3;ctx.stroke();const [x,y]=points[n];
ctx.save();ctx.translate(28+(x-xmin)*scale,452-(y-ymin)*scale);ctx.rotate(-f[n][3]);ctx.beginPath();
ctx.moveTo(9,0);ctx.lineTo(-6,-5);ctx.lineTo(-6,5);ctx.closePath();ctx.fillStyle='#ad4628';ctx.fill();ctx.restore();
ctx.fillStyle='#24594b';for(const [gx,gy] of goals){ctx.strokeRect(25+(gx-xmin)*scale,449-(gy-ymin)*scale,6,6)}
if(rivals.length){ctx.beginPath();ctx.strokeStyle='#8864b2';
for(let i=0;i<=n;i++){const [a,b]=rivals[i];ctx.lineTo(28+(a-xmin)*scale,452-(b-ymin)*scale)}ctx.stroke()}
const image=layers[2][Math.floor(f[n][0])];
if(image){const canvas=document.querySelector('#camera');canvas.style.display='block';const view=canvas.getContext('2d'),
rgba=view.createImageData(96,64),rgb=atob(image);for(let i=0;i<96*64;i++){
for(let j=0;j<3;j++)rgba.data[4*i+j]=rgb.charCodeAt(3*i+j);rgba.data[4*i+3]=255}view.putImageData(rgba,0,0)}
document.querySelector('output').textContent=f[n][0].toFixed(1)+' s　左 '+f[n][4].toFixed(0)+' N　右 '+f[n][5].toFixed(0)+' N'}
slider.max=f.length-1;slider.oninput=draw;draw()</script></html>""", encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source", type=Path)
    p.add_argument("target", type=Path)
    args = p.parse_args()
    render(args.source, args.target)

