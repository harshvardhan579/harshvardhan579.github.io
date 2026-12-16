// Compare the exported, script-free DOM with the text before the redesign.
// Run once with --collect before editing. Keep the snapshot outside the build.
import { existsSync, mkdirSync, readFileSync, writeFileSync } from 'node:fs'
import { dirname } from 'node:path'
import { execFileSync } from 'node:child_process'
import { JSDOM } from 'jsdom'
import ts from 'typescript'

const file = process.argv[3] ?? 'review/content.json'
const read = (path) => readFileSync(path, 'utf8')
// A fresh checkout can recreate the same baseline from the parent revision.
const original = (path) =>
  execFileSync('git', ['show', 'f346c499f54cc2a21d1c3efd91be991bf34b3396:' + path], { encoding: 'utf8' })
const clean = (text) => text.replace(/\s+/g, ' ').trim()
function strings(obj) {
  if (typeof obj === 'string' || typeof obj === 'number') return obj ? [String(obj)] : []
  if (!obj || typeof obj !== 'object') return []
  return Object.entries(obj).flatMap(([key, value]) =>
    ['index', 'number', 'slug', 'id'].includes(key) ? [] : strings(value),
  )
}

function collect() {
  // Resolve the original TypeScript literal data, including social aliases.
  function load(name) {
    const exports = {}
    const source = ts.transpile(original('src/data/' + name + '.ts'), {
      module: ts.ModuleKind.CommonJS,
      target: ts.ScriptTarget.ES2022,
    })
    new Function('exports', 'require', source)(exports, (id) => load(id.slice(2)))
    return exports
  }
  const component = (path) => original('src/components/' + path + '.tsx')
  const paragraphs = (path) =>
    Array.from(component(path).matchAll(/<p(?: [^>]*)?>(.*?)<\/p>/gs), (match) =>
      clean(JSDOM.fragment(match[1]).textContent),
    )
  const personal = {
    intro: paragraphs('home/EditorialHero')[0],
    bio: paragraphs('portfolio/ProfileFile').slice(0, 2),
    focus: Array.from(
      component('portfolio/ProfileFile').matchAll(/title: '(.+)',\s+description: '(.+)',/g),
      ([, title, description]) => ({ title, description }),
    ),
    heading: clean(component('home/EditorialContact').match(/<h2[^>]*>(.*?)<\/h2>/s)[1]),
    invitation: paragraphs('home/EditorialContact')[0],
  }
  const diagrams = {}
  for (const [, slug, html] of component('portfolio/SchematicFigure').matchAll(
    /case '(.+?)':\s+return \((.*?)\);/gs,
  )) {
    // Remove figure numbers, repeated project labels, stage numbers and brackets.
    diagrams[slug] = Array.from(html.matchAll(/>([^<>]+)</g), ([, t]) =>
      clean(t.replace(/^FIG\. .*? — |STAGE \d+( \/ )?|[\[\]↓]/g, '')),
    )
      .filter(Boolean)
      .filter((_, i) => i !== 1)
  }
  const earlier = strings(load('academicProjects'))
  const home = ['contact', 'social', 'principles', 'experience', 'education', 'skills'].flatMap((key) =>
    strings(load(key)),
  )
  const pages = { '/': [...home, ...earlier, ...strings(personal)], '/projects/': [...earlier] }
  for (const p of load('projects').projectsData) {
    for (const path of ['/', '/projects/'])
      pages[path].push(p.title, String(p.year), '/projects/' + p.slug + '/')
    pages['/projects/' + p.slug + '/'] = [...strings(p), ...diagrams[p.slug]]
  }
  return { personal, diagrams, pages }
}

const collecting = process.argv[2] === '--collect'
const snapshot = collecting || !existsSync(file) ? collect() : JSON.parse(read(file))
if (collecting) {
  mkdirSync(dirname(file), { recursive: true })
  writeFileSync(file, JSON.stringify(snapshot, null, 2))
}
let count = 0
for (const [path, expected] of Object.entries(snapshot.pages)) {
  count += expected.length
  if (collecting) continue
  const { document } = new JSDOM(read('out' + path + 'index.html')).window
  document.querySelectorAll('script, style, template, noscript').forEach((node) => node.remove())
  const text = clean(document.body.textContent)
  const links = new Set([...document.links].map((a) => a.getAttribute('href')))
  for (const line of expected) {
    const url = /^(https?:|mailto:|tel:|\/)/.test(line)
    if (url ? links.has(line) : text.includes(clean(line))) continue
    console.error(path, 'missing', line)
    process.exitCode = 1
  }
}
console.log(
  collecting ? 'Collected' : 'Checked',
  count,
  'content entries across',
  Object.keys(snapshot.pages).length,
  'pages',
)
