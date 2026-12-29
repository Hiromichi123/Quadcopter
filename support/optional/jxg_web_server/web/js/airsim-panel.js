const airsimButton = document.getElementById('airsim-open');
const airsimPanel = document.getElementById('airsim-panel');
const airsimFrame = document.getElementById('airsim-frame');

fetch('/api/airsim/status').then(response => {
    if (response.ok) airsimButton.hidden = false;
}).catch(() => {});

airsimButton.addEventListener('click', () => {
    airsimFrame.src = '/airsim/';
    airsimPanel.showModal();
});
airsimPanel.querySelectorAll('[data-airsim-page]').forEach(button => {
    button.addEventListener('click', () => { airsimFrame.src = button.dataset.airsimPage; });
});
airsimPanel.addEventListener('close', () => { airsimFrame.removeAttribute('src'); });
