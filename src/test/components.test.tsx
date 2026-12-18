import { it, expect } from 'vitest'
import { render } from '@testing-library/react'
import { Story } from '@/components/Story'
import { ProjectPage } from '@/components/Pages'
import { projectsData } from '@/data/projects'
import { ids, drawings } from '@/lib/story'
it('puts the story and every link in reading order without scripts', () => {
  const { container } = render(<Story />)
  expect([...container.querySelectorAll('section')].map((s) => s.id)).toEqual(ids)
  expect([...container.querySelectorAll('[data-shape]')].map((s) => s.textContent)).toEqual(drawings)
  expect(container.querySelectorAll('[data-word][tabindex="0"]')).toHaveLength(1)
  expect(container.querySelectorAll('[data-case]')).toHaveLength(6)
  expect(
    container.querySelectorAll('#skills [title],#skills [style],#skills [class*=level]'),
  ).toHaveLength(0)
})
it.each(projectsData)('leads with the explanation for $title', (p) => {
  const { container } = render(<ProjectPage p={p} />)
  expect(container.querySelector('h1')).toHaveTextContent(p.title)
  expect(container.querySelector('.copy')).toHaveTextContent(p.summary)
  expect(container.querySelector('#problem')).toHaveTextContent(p.problem)
  expect(container.querySelector('#interview')).toHaveTextContent(p.interview)
  expect(container.querySelector('details[open]')).toBeNull()
})
