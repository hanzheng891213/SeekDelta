import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'
import { codeInspectorPlugin } from 'code-inspector-plugin'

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
      // 文档、参考与测试产物不参与前端构建；同时跳过编辑器原子写入产生的瞬态目录。
      ignored: ['**/*.tmpdir', '**/*.tmpdir/**', '**/docs/**', '**/references/**', '**/test-results/**'],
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
  },
})
