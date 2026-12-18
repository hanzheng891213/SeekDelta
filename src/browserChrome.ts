/**
 * 浏览器外观（地址栏主题色与内联 favicon）也由当前主题 token 生成，
 * 避免在 index.html 或静态 SVG 中另存一套色值。
 */
export function syncBrowserChrome(): void {
  if (typeof document === 'undefined') return
  const style = getComputedStyle(document.documentElement)
  const read = (token: string): string => {
    const value = style.getPropertyValue(token).trim()
    if (!value) throw new Error(`主题缺少浏览器外观 token：${token}`)
    return value
  }

  let meta = document.querySelector('meta[name="theme-color"]')
  if (!meta) {
    meta = document.createElement('meta')
    meta.setAttribute('name', 'theme-color')
    document.head.append(meta)
  }
  meta.setAttribute('content', read('--meta-theme-color'))

  const background = read('--color-surface')
  const line = read('--color-accent')
  const ink = read('--color-text-primary')
  const signal = read('--color-highlight')
  const svg = [
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 64">',
    `<rect width="64" height="64" fill="${background}"/>`,
    `<path d="M32 7 54 20v24L32 57 10 44V20L32 7Z" fill="none" stroke="${line}" stroke-width="2"/>`,
    `<path d="M32 18v29M32 47 15 33M32 47l17-14" fill="none" stroke="${ink}" stroke-width="3"/>`,
    `<rect x="29.5" y="16" width="5" height="5" fill="${signal}"/>`,
    `<rect x="13" y="31" width="5" height="5" fill="${signal}"/>`,
    `<rect x="46" y="31" width="5" height="5" fill="${signal}"/>`,
    '</svg>',
  ].join('')

  let link = document.querySelector<HTMLLinkElement>('link[rel="icon"]')
  if (!link) {
    link = document.createElement('link')
    link.rel = 'icon'
    document.head.append(link)
  }
  link.type = 'image/svg+xml'
  link.href = `data:image/svg+xml,${encodeURIComponent(svg)}`
}
