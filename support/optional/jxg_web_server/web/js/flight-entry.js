// The journal has its own origin and does not inherit the control APIs.
const button=document.getElementById('wb-journal');
const panel=document.getElementById('wb-journal-panel');
const frame=panel.querySelector('iframe');
const origin='http://'+location.hostname+':18774';
button.onclick=()=>{
  if (!['127.0.0.1','localhost'].includes(location.hostname))return;
  frame.src=origin+'/';
  panel.showModal();
};
document.getElementById('wb-journal-close').onclick=()=>panel.close();
window.addEventListener('message',event=>{
  if (event.source===frame.contentWindow && event.origin===origin && event.data==='close-flight-journal') panel.close();
});
panel.addEventListener('close',()=>{frame.src='about:blank';button.focus();});
