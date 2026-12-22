import { isAbsolute, relative, sep } from 'node:path'
import { fileURLToPath } from 'node:url'
import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'
import { codeInspectorPlugin } from 'code-inspector-plugin'

const projectRoot = fileURLToPath(new URL('.', import.meta.url))
const devWatchPath =
  /^(?:src|css|public)(?:\/|$)|^(?:index\.html|v01\.html|vite\.config\.ts|package\.json|package-lock\.json)$/

function isIgnoredWatchPath(filePath: string) {
  const relativePath = relative(projectRoot, filePath).split(sep).join('/')
  if (!relativePath) return false
  if (relativePath === '..' || relativePath.startsWith('../') || isAbsolute(relativePath)) return true
  return !devWatchPath.test(relativePath)
}

export default defineConfig({
  plugins: [
    // 开发期工具：按住 Alt+Shift 点击页面元素可跳到对应源码；不会进入生产构建
    codeInspectorPlugin({
      bundler: 'vite',
    }),
    vue(),
  ],
  server: {
    host: '127.0.0.1',
    port: 5690,
    strictPort: true,
    watch: {
      // 只监听真正参与前端开发的源码、样式、静态资源与入口配置；
      // 文档、归档、测试产物以及编辑器原子写入的瞬态文件不进入监听，避免 Windows EBUSY 中断服务。
      ignored: isIgnoredWatchPath,
    },
  },
  preview: {
    host: '127.0.0.1',
    port: 5691,
    strictPort: true,
  },
  build: {
    target: 'es2022',
    sourcemap: false,
    rollupOptions: {
      input: {
        // 主工作台入口保持不变；/v01.html 是独立的 V0.1 技术预研核验页，不污染产品工作台。
        main: fileURLToPath(new URL('index.html', import.meta.url)),
        v01: fileURLToPath(new URL('v01.html', import.meta.url)),
      },
    },
  },
})
