from study import *
def summarize(g,hyp,changes,why,next_step):
    a=[x for x in rows() if x['group']==g]
    assert a
    v=[x for x in a if x['valid']]
    o=[x for x in v if x['ok']]
    b=min(a,key=quality)
    with (E.parent/'research_log.md').open('a') as f:
        f.write(f"""
## {g} ｜ V{a[0]['i']:03}–V{a[-1]['i']:03}

- 假設：{hyp}
- 修改：{changes}
- 量測：{len(a)} 回合，{len(o)}/{len(v)} 有效樣本達標，異常 {len(a)-len(v)}。合計 {sum(x['steps'] for x in a):,} 步，批次首尾 {a[-1]['finish']-a[0]['start']:.3f} s，逐例牆鐘加總 {sum(x['elapsed'] for x in a):.3f} s。最高上升 {100*max(x['h'] for x in a):.5f} cm。達標時間中位數 {np.median([x['steps'] for x in o])*.001 if o else '—'} s。
- 批內開發分數首選 V{b['i']:03}，{b['steps']} 步，峰值側移 {b['xy']:.3f} mm，最大姿態偏轉 {b['tilt']:.3f}°，單點峰力 {b['peak']:.3f} N，手塊最大接觸深度 {b['depth']:.4f} mm。
- 分析與取捨：{why}
- 下一步：{next_step}
""")
if __name__=='__main__':
    a=[x for x in rows() if x['group']==sys.argv[1]]
    print(len(a),sum(x['ok'] for x in a))
    for x in sorted(a,key=quality)[:6]:
        print(x['i'],round(quality(x)[1],2),x['steps'],*[round(x[k],3) for k in ['xy','tilt','peak','depth','minF']], {k:v for k,v in params(x['i']).items() if v!=base.get(k)})
    print('failed',[x['i'] for x in a if not x['ok']][:20])
