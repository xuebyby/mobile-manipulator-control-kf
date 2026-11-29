const fs=require('fs'),vm=require('vm');const html=fs.readFileSync(require('path').join(__dirname,'../results_random/replay.html'),'utf8');const script=html.split('<script>')[1].split('</script>')[0];
const context=new Proxy({}, {get:(o,k)=>()=>{}});const els={};function el(id){return els[id]??=( {value:({method:'overlap',robust:'false',rate:'1'})[id]||'',max:1,width:680,height:440,textContent:'',add(){},getContext(){return context}})};
const sandbox={document:{getElementById:el},Option:function(){},requestAnimationFrame(){},console};vm.createContext(sandbox);vm.runInContext(script,sandbox);
for(const scene of ['open_floor','narrow_aisle','occluded_dock'])for(const method of ['coupled','overlap'])for(const robust of ['false']){el('scene').value=scene;el('method').value=method;el('robust').value=robust;vm.runInContext('load();t=Number($("seek").max)/2;render();t=Number($("seek").max);render()',sandbox);}
console.log('Random demo selections and midpoint/end rendering passed');
