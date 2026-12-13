// Home Assistant exposes the visible heading through the sidebar-title attribute.
customElements.whenDefined("ha-sidebar").then(async () => {
  const app = document.querySelector("home-assistant");
  await app?.updateComplete;
  const main = app?.shadowRoot?.querySelector("home-assistant-main");
  await main?.updateComplete;
  const sidebar = main?.shadowRoot?.querySelector("ha-sidebar");
  sidebar?.setAttribute("sidebar-title", "Lab Assistant");
});
