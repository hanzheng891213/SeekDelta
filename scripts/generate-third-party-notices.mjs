import { execSync } from 'node:child_process'
import { readFile, writeFile } from 'node:fs/promises'
import path from 'node:path'
import process from 'node:process'

// 只列出生产依赖闭包（dependencies 及其传递依赖），不把开发工具混入对外声明。
const root = path.resolve(process.cwd())
const output = execSync('npm ls --omit=dev --all --parseable', {
  cwd: root,
  encoding: 'utf8',
  stdio: ['ignore', 'pipe', 'ignore'],
})

const licenseFileOrder = ['LICENSE', 'LICENSE.txt', 'LICENSE.md', 'LICENCE', 'COPYING', 'NOTICE']
const packages = []

for (const entry of [...new Set(output.split(/\r?\n/).filter(Boolean))]) {
  const directory = path.resolve(entry)
  if (directory === root) continue // 项目自身，不列入第三方声明

  const manifest = JSON.parse(await readFile(path.join(directory, 'package.json'), 'utf8'))
  const license =
    typeof manifest.license === 'string' ? manifest.license : (manifest.license?.type ?? 'UNKNOWN')
  let licenseText = ''

  for (const name of licenseFileOrder) {
    try {
      licenseText = (await readFile(path.join(directory, name), 'utf8')).replace(/\r\n/g, '\n').trimEnd()
      break
    } catch {
      // 按优先级尝试下一个常见文件名；全部找不到时在下面报错。
    }
  }
  if (!licenseText) throw new Error(`No license file found for ${manifest.name}@${manifest.version}`)

  const repository =
    typeof manifest.repository === 'string' ? manifest.repository : manifest.repository?.url
  packages.push({ name: manifest.name, version: manifest.version, license, repository, licenseText })
}

packages.sort((a, b) => (a.name === b.name ? a.version.localeCompare(b.version) : a.name.localeCompare(b.name)))
const generatedOn = new Intl.DateTimeFormat('en-CA', {
  timeZone: 'Asia/Shanghai',
  year: 'numeric',
  month: '2-digit',
  day: '2-digit',
}).format(new Date())

const lines = [
  '# Third-Party Notices',
  '',
  '> 项目：**SeekDelta**（机械臂运动方案变更影响分析与回归验证系统）  ',
  '> 项目自身许可证：**Apache-2.0**，见 [LICENSE](LICENSE)。  ',
  `> 生成日期：${generatedOn}（Asia/Shanghai）  `,
  `> 范围：\`npm ls --omit=dev --all --parseable\` 报告的生产依赖闭包，共 ${packages.length} 个第三方包（含传递依赖）。`,
  '',
  '本文件记录项目安装的生产依赖及其随包许可证原文。每个第三方包仍适用其自身许可证；',
  '项目的 Apache-2.0 许可证不改变这些条款。`devDependencies` 仅用于开发、测试与构建，不在下表内。',
  '若单独分发 `dist/`、安装包或其他包含第三方代码的产物，应同时附带本文件与 [LICENSE](LICENSE)。',
  '',
  '## 清单',
  '',
  '| 包 | 版本 | 许可证 |',
  '| --- | --- | --- |',
  ...packages.map((item) => `| \`${item.name}\` | ${item.version} | ${item.license} |`),
  '',
  '## 许可证原文',
  '',
]

for (const item of packages) {
  lines.push(`### ${item.name} ${item.version} — ${item.license}`, '')
  if (item.repository) lines.push(`来源：<${item.repository.replace(/^git\+/, '').replace(/\.git$/, '')}>`, '')
  lines.push('````text', item.licenseText, '````', '')
}

lines.push(
  '---',
  '',
  '本文件由 `npm run notices`（`scripts/generate-third-party-notices.mjs`）根据已安装且由 `package-lock.json` 锁定的版本生成。',
  '',
)

await writeFile(path.join(root, 'THIRD_PARTY_NOTICES.md'), lines.join('\n'), 'utf8')
console.log(`Wrote THIRD_PARTY_NOTICES.md with ${packages.length} production third-party packages.`)
