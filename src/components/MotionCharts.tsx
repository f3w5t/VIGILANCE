import { useMemo } from 'react';
import { SimulationResult } from '../engine/physics';
function Trace({ result, time, kind }: { result: SimulationResult; time: number; kind: 'speed'|'distance' }) {
  const data = useMemo(() => {
    const raw = result.samples; const stride = Math.max(1,Math.ceil(raw.length/160));
    return raw.filter((_,i)=>i%stride===0 || i===raw.length-1).map(s=>({t:s.t,y:kind==='speed'?s.ego.speed*3.6:s.ego.distanceTravelled}));
  },[result,kind]);
  const w=520,h=180,pad={l:45,r:12,t:10,b:30}; const xmax=Math.max(.1,data.at(-1)?.t??0), ymax=Math.max(1,...data.map(d=>d.y))*1.12;
  const X=(x:number)=>pad.l+x/xmax*(w-pad.l-pad.r), Y=(y:number)=>h-pad.b-y/ymax*(h-pad.t-pad.b);
  const past=data.filter(d=>d.t<=time), future=data.filter(d=>d.t>=time); const path=(items:typeof data)=>items.map((d,i)=>`${i?'L':'M'}${X(d.t).toFixed(1)},${Y(d.y).toFixed(1)}`).join(' ');
  const current=data.reduce((a,b)=>Math.abs(b.t-time)<Math.abs(a.t-time)?b:a,data[0]??{t:0,y:0});
  return <svg className="chart-svg" viewBox={`0 0 ${w} ${h}`} role="img" aria-label={`${kind} versus time chart`}>
    {[0,.25,.5,.75,1].map(f=><g key={f}><line x1={pad.l} y1={Y(ymax*f)} x2={w-pad.r} y2={Y(ymax*f)} stroke="rgba(149,174,191,.13)"/><text x={pad.l-7} y={Y(ymax*f)+4} textAnchor="end" fill="#8095a3" fontSize="10">{(ymax*f).toFixed(0)}</text></g>)}
    <line x1={pad.l} y1={h-pad.b} x2={w-pad.r} y2={h-pad.b} stroke="#536775"/><line x1={pad.l} y1={pad.t} x2={pad.l} y2={h-pad.b} stroke="#536775"/>
    <path d={path(past)} fill="none" stroke="#58d6e5" strokeWidth="2.5"/><path d={path(future)} fill="none" stroke="#58d6e5" strokeWidth="2" strokeDasharray="5 5" opacity=".6"/>
    <line x1={X(time)} y1={pad.t} x2={X(time)} y2={h-pad.b} stroke="#f2c36b" strokeDasharray="3 4"/><circle cx={X(current.t)} cy={Y(current.y)} r="4" fill="#f2c36b"/>
    <text x={w/2} y={h-5} textAnchor="middle" fill="#8095a3" fontSize="10">Time (s)</text><text transform={`translate(12 ${h/2}) rotate(-90)`} textAnchor="middle" fill="#8095a3" fontSize="10">{kind==='speed'?'Speed (km/h)':'Distance (m)'}</text>
  </svg>;
}
export function SpeedChart({ result,time }: { result:SimulationResult; time:number }) { return <Trace result={result} time={time} kind="speed"/>; }
export function DistanceChart({ result,time }: { result:SimulationResult; time:number }) { return <Trace result={result} time={time} kind="distance"/>; }
