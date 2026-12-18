import { it, expect } from 'vitest'
import { projectsData } from '@/data/projects'
import { academicProjectsData } from '@/data/academicProjects'
import { experienceData } from '@/data/experience'
import { educationData } from '@/data/education'
import { contactData } from '@/data/contact'
import facts from './facts.json'

it('keeps project names, dates, stacks and published URLs', () => {
  expect(projectsData).toMatchObject(facts.projects)
  expect(academicProjectsData).toMatchObject(facts.earlier)
  expect(academicProjectsData.filter((p) => !('github' in p))).toHaveLength(
    facts.earlier.filter((p) => !p.github).length,
  )
  expect(new Set([...projectsData, ...academicProjectsData].map((p) => p.slug)).size).toBe(18)
})
it('keeps roles, schools, degrees, contact details and dates', () => {
  expect(experienceData).toMatchObject(facts.jobs)
  expect(educationData).toMatchObject(facts.schools)
  expect(contactData).toMatchObject({
    resumeUrl: '/Harshvardhan_Resume_August.pdf',
    emailHref: 'mailto:harshvardhan1singh1@gmail.com',
    linkedin: 'https://linkedin.com/in/harshvardhan2',
    github: 'https://github.com/harshvardhan579',
  })
})
it('protects measurements and limits what the search can promise', () => {
  const [api, civic, games, news, form, scheduler] = projectsData.map((p) => p.results.join(' '))
  for (const number of ['1,072', '80%', '50', '0 ms']) expect(api).toContain(number)
  expect(civic).toContain('10K+')
  for (const number of ['5', '0 KB', '60 FPS', '200 KB']) expect(games).toContain(number)
  expect(news).toMatch(/citations?.*only.*links?.*search/i)
  expect(JSON.stringify(projectsData[3])).not.toMatch(/100%|zero hallucination/i)
  expect(form).toContain('1 KB/s')
  expect(form).toContain('3 MB/s')
  expect(form).toContain(((1 - 1 / 3000) * 100).toFixed(2) + '%')
  expect(form).not.toContain('99.8%')
  expect(scheduler).toMatch(/28%.*FIFO/)
})
