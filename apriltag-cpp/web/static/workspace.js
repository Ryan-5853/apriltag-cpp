const workspace = (() => {
  const tabs = [...document.querySelectorAll('[role="tab"]')];
  const activities = new Set();
  let active;

  function select(id, focus = false) {
    const next = tabs.find(tab => tab.id === 'tab-' + id) || tabs[0];
    for (const tab of tabs) {
      const current = tab === next;
      tab.setAttribute('aria-selected', String(current));
      tab.tabIndex = current ? 0 : -1;
      document.getElementById(tab.getAttribute('aria-controls')).hidden = !current;
    }
    if (focus) next.focus();
    if (active !== next) {
      active = next;
      document.dispatchEvent(new CustomEvent('workspacechange'));
    }
  }

  function navigate(tab, focus = false) {
    const id = tab.id.slice(4);
    const hash = '#' + id;
    if (location.hash !== hash) history.pushState(null, '', hash);
    select(id, focus);
  }

  for (const [index, tab] of tabs.entries()) {
    tab.addEventListener('click', () => navigate(tab));
    tab.addEventListener('keydown', event => {
      const target = {
        ArrowLeft: (index - 1 + tabs.length) % tabs.length,
        ArrowRight: (index + 1) % tabs.length,
        Home: 0,
        End: tabs.length - 1
      }[event.key];
      if (target === undefined) return;
      event.preventDefault();
      navigate(tabs[target], true);
    });
  }

  for (const link of document.querySelectorAll('[data-tab-link]')) {
    link.addEventListener('click', event => {
      if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
      event.preventDefault();
      const tab = document.getElementById('tab-' + link.hash.slice(1));
      navigate(tab, true);
      tab.scrollIntoView({block:'nearest'});
    });
  }

  function followLocation() {
    select(location.hash.slice(1));
  }

  window.addEventListener('hashchange', followLocation);
  window.addEventListener('popstate', followLocation);
  followLocation();

  function show(id, text, tone = '') {
    const node = document.getElementById(id);
    if (node.textContent !== text) node.textContent = text;
    if (tone) node.dataset.tone = tone;
    else delete node.dataset.tone;
  }

  function busy(button, pending) {
    if (pending) button.setAttribute('aria-busy', 'true');
    else button.removeAttribute('aria-busy');
  }

  function activity(name, active) {
    if (active) activities.add(name);
    else activities.delete(name);
    show('activityBadge', [...activities].join(' · '), 'pending');
    document.getElementById('activityBadge').hidden = activities.size === 0;
  }

  return {show, busy, activity};
})();
