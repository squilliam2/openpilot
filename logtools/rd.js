(function(W){
const SP=W.SP=W.SP||{};
const T32=4294967296;
const f32=new DataView(new ArrayBuffer(8));
function msgs(buf,cb){const dv=new DataView(buf.buffer,buf.byteOffset,buf.byteLength);let p=0;const n=buf.byteLength;
 while(p+8<=n){const c=dv.getUint32(p,true)+1;if(c>512)throw new Error('capnp seg count @'+p);let h=4+4*c;if(h%8)h+=4;const segs=[];let q=p+h;
  for(let i=0;i<c;i++){segs.push(q);q+=dv.getUint32(p+4+4*i,true)*8;}if(q>n)break;cb({dv,buf,segs});p=q;}}
function rp(m,seg,w){const dv=m.dv;let a=m.segs[seg]+w*8;let lo=dv.getUint32(a,true),hi=dv.getUint32(a+4,true);if(lo===0&&hi===0)return null;
 if((lo&3)===2){const dbl=(lo>>>2)&1,pad=lo>>>3,s=hi;const b=m.segs[s]+pad*8;
  if(!dbl){lo=dv.getUint32(b,true);hi=dv.getUint32(b+4,true);return{seg:s,word:pad+1+((lo|0)>>2),lo,hi};}
  const flo=dv.getUint32(b,true),fhi=dv.getUint32(b+4,true);return{seg:fhi,word:flo>>>3,lo:dv.getUint32(b+8,true),hi:dv.getUint32(b+12,true)};}
 return{seg,word:w+1+((lo|0)>>2),lo,hi};}
function st(m,seg,w){const r=rp(m,seg,w);if(!r)return null;return{m,seg:r.seg,word:r.word,dw:r.hi&0xFFFF,pc:r.hi>>>16};}
function ls(m,seg,w){const r=rp(m,seg,w);if(!r)return null;const es=r.hi&7,cnt=r.hi>>>3;
 if(es===7){const b=m.segs[r.seg]+r.word*8;const tlo=m.dv.getUint32(b,true),thi=m.dv.getUint32(b+4,true);return{seg:r.seg,word:r.word+1,es,count:tlo>>>2,dw:thi&0xFFFF,pc:thi>>>16};}
 return{seg:r.seg,word:r.word,es,count:cnt};}
const CACHE={};
function parse(code){let c=CACHE[code];if(c)return c;const m=/^([a-zA-Z])(\d+)([A-Za-z0-9]*)(?:\^(\d+))?(?:@(\d+)=(\d+))?$/.exec(code);
 c={k:m[1],o:+m[2],x:m[3],def:m[4]!==undefined?+m[4]:0,ud:m[5]!==undefined?+m[5]:-1,uv:m[6]!==undefined?+m[6]:-1};CACHE[code]=c;return c;}
function raw16(s,off){if((off*2+2)>s.dw*8)return 0;return s.m.dv.getUint16(s.m.segs[s.seg]+s.word*8+off*2,true);}
function data(s,c){const base=s.m.segs[s.seg]+s.word*8,dv=s.m.dv,lim=s.dw*8,o=c.o;
 switch(c.k){
 case 'b':{if((o>>3)>=lim)return !!c.def;return !!(((dv.getUint8(base+(o>>3))>>(o&7))&1)^c.def);}
 case 'f':{if(o*4+4>lim)return 0;f32.setUint32(0,(dv.getUint32(base+o*4,true)^c.def)>>>0,true);return f32.getFloat32(0,true);}
 case 'd':{if(o*8+8>lim)return 0;return dv.getFloat64(base+o*8,true);}
 case 'u':return o*4+4>lim?0:(dv.getUint32(base+o*4,true)^c.def)>>>0;
 case 'i':return o*4+4>lim?0:(dv.getUint32(base+o*4,true)^c.def)|0;
 case 'h':return o*2+2>lim?c.def:(dv.getUint16(base+o*2,true)^c.def);
 case 'H':return o*2+2>lim?0:((dv.getUint16(base+o*2,true)^c.def)<<16)>>16;
 case 'c':return o+1>lim?0:dv.getUint8(base+o)^c.def;
 case 'C':return o+1>lim?0:((dv.getUint8(base+o)^c.def)<<24)>>24;
 case 'q':return o*8+8>lim?0:dv.getUint32(base+o*8+4,true)*T32+dv.getUint32(base+o*8,true);
 case 'Q':return o*8+8>lim?0:dv.getInt32(base+o*8+4,true)*T32+dv.getUint32(base+o*8,true);}
 throw new Error('bad code '+c.k);}
function list(s,pw,x){const l=ls(s.m,s.seg,pw);if(!l)return[];const out=[],dv=s.m.dv,b=s.m.segs[l.seg]+l.word*8;
 if(x.length>1){const step=l.dw+l.pc;for(let i=0;i<l.count;i++)out.push({m:s.m,seg:l.seg,word:l.word+i*step,dw:l.dw,pc:l.pc,T:x});return out;}
 for(let i=0;i<l.count;i++){switch(x){case 'f':out.push(dv.getFloat32(b+4*i,true));break;case 'd':out.push(dv.getFloat64(b+8*i,true));break;
  case 'h':out.push(dv.getUint16(b+2*i,true));break;case 'u':out.push(dv.getUint32(b+4*i,true));break;case 'c':out.push(dv.getUint8(b+i));break;
  case 'b':out.push(!!((dv.getUint8(b+(i>>3))>>(i&7))&1));break;}}return out;}
// g(structRef, field): structRef has .T (spec type name)
function g(s,name){if(!s)return undefined;const spec=SP.SPEC[s.T];const code=spec&&spec[name];if(!code)throw new Error('no field '+s.T+'.'+name);const c=parse(code);
 if(c.ud>=0&&raw16(s,c.ud)!==c.uv)return undefined;
 if('bfduihHcCqQ'.includes(c.k)&&c.k!=='l')return data(s,c);
 if(c.o>=s.pc)return c.k==='l'||c.k==='L'?[]:null;
 const pw=s.word+s.dw+c.o;
 if(c.k==='p'){const r=st(s.m,s.seg,pw);if(r)r.T=c.x;return r;}
 if(c.k==='l'||c.k==='L')return list(s,pw,c.x);
 if(c.k==='t'||c.k==='y'){const l=ls(s.m,s.seg,pw);if(!l)return c.k==='t'?'':new Uint8Array(0);const st0=s.m.segs[l.seg]+l.word*8;const bytes=s.m.buf.subarray(st0,st0+l.count);
  if(c.k==='y')return bytes;let r='';for(let k=0;k<bytes.length-1;k++)r+=String.fromCharCode(bytes[k]);return r;}
 throw new Error('bad kind '+c.k);}
function events(buf,cb){const E=SP.SPEC._ev;msgs(buf,m=>{const ev=st(m,0,0);const d=raw16(ev,E.disc);const w=E.map[d];
 const t=m.dv.getUint32(m.segs[0]+ev.word*8,true)+m.dv.getUint32(m.segs[0]+ev.word*8+4,true)*T32;
 if(!w){cb(null,t,null,d);return;}const c=parse(E.t[w]);const pw=ev.word+ev.dw+c.o;
 let v;if(c.k==='p'){v=st(m,ev.seg,pw);if(v)v.T=c.x;}else v=list(ev,pw,c.x);cb(w,t,v,d,ev);});}
SP.g=g;SP.events=events;SP.msgs=msgs;
})(typeof window!=='undefined'?window:globalThis);
