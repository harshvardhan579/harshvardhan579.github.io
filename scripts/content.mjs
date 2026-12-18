import { JSDOM } from 'jsdom'
import ts from 'typescript'
import { readFileSync } from 'node:fs'
import assert from 'node:assert/strict'
const read = (file) => readFileSync(file, 'utf8')
const clean = (t) => String(t).replace(/\s+/g, ' ').trim()
function load(name) {
  const values = {}
  new Function(
    'exports',
    ts.transpile(read('src/data/' + name + '.ts'), {
      module: ts.ModuleKind.CommonJS,
      target: ts.ScriptTarget.ES2022,
    }),
  )(values)
  return values[name + 'Data'] ?? values[name]
}
let checks = 0
function html(path) {
  const d = new JSDOM(read('out/' + path + 'index.html')).window.document
  d.querySelectorAll('script,style,noscript').forEach((s) => s.remove())
  const body = clean(d.body.textContent)
  assert.doesNotMatch(body, /—|99\.8%|zero hallucination|family/i)
  const targets = [...d.querySelectorAll('a')].map((a) => a.getAttribute('href'))
  function check(...parts) {
    for (const part of parts.flat(Infinity)) {
      if (!part) continue
      const match = /^(?:https?:|mailto:|tel:|\/)/.test(part)
        ? targets.includes(part)
        : body.includes(clean(part))
      assert(match, path + ' missing ' + part)
      checks++
    }
  }
  return { check, d }
}
const home = html(''),
  work = html('projects/')
const person = load('contact')
home.check(
  person.name,
  person.resumeUrl,
  person.github,
  person.linkedin,
  person.emailHref,
  person.email,
  load('profile').intro,
  'FacebookAI/roberta-base',
)
const prototype = new JSDOM(read('reference/night-prototype.html')).window.document
const about = (d) => [...d.querySelectorAll('h2,p')].map((el) => clean(el.textContent))
assert.deepEqual(about(home.d.querySelector('#about')), about(prototype.querySelector('#ab')))
for (const g of load('skills')) home.check(g.title, g.skills)
for (const p of load('projects')) {
  const path = 'projects/' + p.slug + '/'
  home.check(p.title, p.summary, p.shortTools, '/' + path, p.live, p.github)
  work.check(p.title, p.summary, '/' + path)
  const detail = html(path)
  detail.check(
    p.year,
    p.title,
    p.summary,
    p.problem,
    p.interview,
    p.steps,
    p.decisions,
    p.technologies,
    p.results,
    p.next,
    p.live,
    p.github,
  )
  for (const c of p.code) detail.check(c.caption, c.filename, c.code)
}
for (const p of load('academicProjects'))
  work.check(p.title, p.summary, p.technologies, p.institution, p.period, p.github)
for (const j of load('experience')) {
  home.check(j.company, j.role)
  work.check(j.company, j.role, j.period, j.location, j.technologies, j.summary, j.bullets)
}
for (const d of load('education')) {
  home.check(d.institution, d.period)
  work.check(d.institution, d.degree, d.location, d.major, d.period, d.focus, d.coursework)
}
console.log(checks + ' values and the exact About text verified across eight exported documents.')
