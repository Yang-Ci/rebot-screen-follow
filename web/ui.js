// Shared, offline-only appearance and navigation. Set the palette before first paint.
(() => {
  'use strict';
  const root=document.documentElement, key='rebot.appearance';
  const preference=window.matchMedia('(prefers-color-scheme: dark)');
  let chosen;
  try{ chosen=localStorage.getItem(key); }catch{}
  const resolve=theme=>theme==='light'||theme==='dark'?theme:preference.matches?'dark':'light';
  root.dataset.theme=resolve(chosen);
  // The header and favicon share the same self-contained vector mark.
  const brand=`<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 52 44" aria-hidden="true">
    <defs>
      <linearGradient id="shell" x2="0" y2="1">
        <stop stop-color="#fff"/><stop offset=".58" stop-color="#edf1f6"/><stop offset="1" stop-color="#bdc7d4"/>
      </linearGradient>
      <linearGradient id="visor" x2=".25" y2="1">
        <stop stop-color="#323d50"/><stop offset=".5" stop-color="#121a25"/><stop offset="1" stop-color="#060910"/>
      </linearGradient>
      <linearGradient id="led" x2="0" y2="1">
        <stop stop-color="#acfbff"/><stop offset=".55" stop-color="#50d5ff"/><stop offset="1" stop-color="#439cff"/>
      </linearGradient>
    </defs>
    <rect x="1" y="15" width="50" height="15" rx="5" fill="url(#shell)" stroke="#a4adba"/>
    <path d="M26 3C9 3 5 8 5 22s6 18 21 18 21-4 21-18S43 3 26 3Z" fill="url(#shell)" stroke="#aab3c0"/>
    <path d="M26 8c-14 0-17 3-17 14 0 9 4 12 17 12s17-3 17-12C43 11 40 8 26 8Z" fill="url(#visor)" stroke="#fff" stroke-width="1.2"/>
    <path d="M13 15q2-5 13-5t13 5q-3-2-13-2t-13 2" fill="#fff" opacity=".12"/>
    <g class="eyes" fill="url(#led)"><rect x="17" y="15" width="5" height="12" rx="2.5"/><rect x="30" y="15" width="5" height="12" rx="2.5"/></g>
  </svg>`;
  const favicon=document.createElement('link');
  favicon.rel='icon';
  favicon.href='data:image/svg+xml,'+encodeURIComponent(brand);
  document.head.append(favicon);
  const shapes={
    live:'<path d="M3 8V6a3 3 0 0 1 3-3h2m8 0h2a3 3 0 0 1 3 3v2m0 8v2a3 3 0 0 1-3 3h-2m-8 0H6a3 3 0 0 1-3-3v-2M8.5 9v1.5m7-1.5v1.5M12 9v4h-1.5M8.5 15.5a5 5 0 0 0 7 0"/>',
    cube:'<path d="m12 2 9 5v10l-9 5-9-5V7l9-5ZM3.8 7.5 12 12l8.2-4.5M12 12v9.5"/>',
    sliders:'<path d="M4 5h16M4 12h16M4 19h16"/><path fill="var(--surface)" d="M7 3h3v4H7zm7 7h3v4h-3zm-8 7h3v4H6z"/>',
    controls:'<path d="M5 3v8m0 4v6m7-18v3m0 4v11m7-18v11m0 4v3"/><circle cx="5" cy="13" r="2.2"/><circle cx="12" cy="8" r="2.2"/><circle cx="19" cy="16" r="2.2"/>',
    replay:'<circle cx="12" cy="12" r="9"/><path d="m10 8.5 5.5 3.5-5.5 3.5z" fill="currentColor"/>',
    sun:'<circle cx="12" cy="12" r="4.2"/><path d="M12 1.5V4m0 16v2.5M1.5 12H4m16 0h2.5M4.6 4.6l1.8 1.8m11.2 11.2 1.8 1.8m0-14.8-1.8 1.8M6.4 17.6l-1.8 1.8"/>',
    moon:'<path d="M20.9 14.3A9 9 0 0 1 9.7 3.1a9 9 0 1 0 11.2 11.2Z"/>',
    camera:'<rect x="2.5" y="5.5" width="19" height="13" rx="5"/><circle cx="12" cy="12" r="3.3"/><path d="M6.1 10h.1m11.6 4h.1"/>',
    video:'<rect x="2" y="5.5" width="14" height="13" rx="3"/><path d="m16 10 5-3a.5.5 0 0 1 .8.4v9.2a.5.5 0 0 1-.8.4l-5-3"/>',
    reset:'<path d="M3.3 10a8.7 8.7 0 1 1 1 6M3 4v6h6"/>',
    expand:'<path d="M9 4H4v5m11-5h5v5M4 15v5h5m6 0h5v-5"/>',
    close:'<path d="M4 9h5V4m11 5h-5V4M9 20v-5H4m11 5v-5h5"/>',
    rotate:'<path d="M17 7.5C20 8.4 22 10 22 12s-2 3.6-5 4.5M7 16.5C4 15.6 2 14 2 12c0-2.8 4.5-5 10-5h1m-3-3 3 3-3 3"/><rect x="10" y="13" width="4" height="6" rx="1.5"/>',
    home:'<path d="m2 11 10-8 10 8m-17-2v10a1 1 0 0 0 1 1h4v-6h4v6h4a1 1 0 0 0 1-1V9"/>',
    play:'<path d="m6 4 14 8-14 8z" fill="currentColor"/>',
    pause:'<path d="M8 5v14m8-14v14" stroke-width="4"/>',
    power:'<path d="M12 2v10M7 5a9 9 0 1 0 10 0"/>',
    eye:'<path d="M2 12s3.2-7 10-7 10 7 10 7-3.2 7-10 7S2 12 2 12Z"/><circle cx="12" cy="12" r="3"/>',
    focus:'<circle cx="12" cy="12" r="7"/><path d="M12 2v4m0 12v4M2 12h4m12 0h4"/><circle cx="12" cy="12" r="1.5"/>',
    move:'<path d="M12 2v20M2 12h20M9 5l3-3 3 3m0 14-3 3-3-3M5 15l-3-3 3-3m14 0 3 3-3 3"/>',
    zoomIn:'<path d="M5 12h14M12 5v14"/>',zoomOut:'<path d="M5 12h14"/>',
    info:'<circle cx="12" cy="12" r="9"/><path d="M12 11v5m0-9v.2"/>',
    shield:'<path d="M12 2c2.2 1.8 5 2.8 8 3v7c0 5-5.5 8.6-8 10-2.5-1.4-8-5-8-10V5c3-.2 5.8-1.2 8-3Z"/><path d="m8.5 12 2.5 2.5 4.5-5"/>',
    keyboard:'<rect x="2" y="5" width="20" height="14" rx="3"/><path d="M6 9h.1m3.9 0h.1m3.9 0h.1m3.9 0h.1M6 12h.1m3.9 0h.1m3.9 0h.1m3.9 0h.1M8.5 15.5h7"/>',
  };
  function icon(name,size=20){
    return '<svg class="ui-icon" aria-hidden="true" width="'+size+'" height="'+size+'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.75" stroke-linecap="round" stroke-linejoin="round">'+shapes[name]+'</svg>';
  }
  function paintRange(input){
    const fraction=(input.valueAsNumber-Number(input.min))/(Number(input.max)-Number(input.min));
    input.style.setProperty('--progress',100*fraction+'%');
  }
  window.RebotUI={icon,paintRange};
  function applyTheme(value){
    chosen=value;
    const theme=resolve(value),changed=root.dataset.theme!==theme;
    root.dataset.theme=theme;
    document.querySelectorAll('.appearance [data-set-theme]').forEach(button=>{
      button.setAttribute('aria-pressed',String(button.dataset.setTheme===theme));
    });
    if(changed)window.dispatchEvent(new CustomEvent('rebot-theme',{detail:theme}));
  }
  window.addEventListener('storage',event=>{if(event.key===key||!event.key)applyTheme(event.newValue);});
  preference.addEventListener('change',()=>{if(!chosen)applyTheme(null);});
  // When tabbing through the view toolbar, Space must operate the focused
  // button rather than start tracking. Pointer users keep page shortcuts.
  const viewButtons='.appearance button, .view-tools button, #resetView, #refresh, #rescan, #swap, #key1';
  document.addEventListener('click',event=>{
    if(event.detail>0)event.target.closest?.(viewButtons)?.blur();
  });
  window.addEventListener('keydown',event=>{
    if(event.code!=='Space'||event.defaultPrevented||event.isComposing||event.metaKey||event.altKey||event.ctrlKey||event.shiftKey)return;
    const button=event.target.closest?.(viewButtons);
    if(!button || !button.matches(':focus-visible'))return;
    event.preventDefault();
    if(!event.repeat)button.click();
  },true);
  function layout(){
    for(const input of document.querySelectorAll('input[type=range]:not(#seek)')){
      paintRange(input);
      input.addEventListener('input',()=>paintRange(input));
    }
    const bar=document.querySelector('.appbar');
    if(!bar)return;
    const page=bar.dataset.page;
    const links=[
      ['live','screen-live.html','live','屏幕跟随'],['console','index.html','controls','控制台'],
      ['sim','screen.html','cube','模拟实验'],['replay','replay.html','replay','动作回放']
    ];
    const locked=document.getElementById('screenLab')?.hidden;
    const tabs=links.map(([id,href,glyph,label])=>{
      const lab=page==='console'&&id==='sim'?' id="screenLab"'+(locked?' hidden':''):'';
      return '<a href="'+href+'"'+lab+(page===id?' aria-current="page"':'')+'>'+icon(glyph,18)+label+'</a>';
    }).join('');
    const nav=page==='offline'?'<span class="offline-name">离线回放</span>':'<nav class="tabs" aria-label="主要页面">'+tabs+'</nav>';
    const themes=[['light','sun','浅色模式'],['dark','moon','暗夜模式']].map(([theme,glyph,name])=>
      '<button type="button" data-set-theme="'+theme+'" aria-label="'+name+'" title="'+name+'">'+icon(glyph,18)+'</button>').join('');
    bar.innerHTML='<div class="bar-inner"><div class="identity"><span class="mark">'+brand+'</span>reBot<span class="model">B601-RS</span></div>'+nav+
      '<div class="appearance" role="group" aria-label="外观">'+themes+'</div></div>';
    bar.querySelector('[aria-current=page]')?.addEventListener('click',event=>{
      if(!event.metaKey && !event.ctrlKey && !event.shiftKey && !event.altKey)event.preventDefault();
    });
    bar.querySelectorAll('[data-set-theme]').forEach(button=>button.addEventListener('click',()=>{
      const value=button.dataset.setTheme;
      try{localStorage.setItem(key,value);}catch{}
      applyTheme(value);
    }));
    applyTheme(chosen);
    document.querySelectorAll('[data-icon]').forEach(el=>{
      if(shapes[el.dataset.icon])el.innerHTML=icon(el.dataset.icon,Number(el.dataset.size)||20);
    });
  }
  document.addEventListener('DOMContentLoaded',layout,{once:true});
})();
