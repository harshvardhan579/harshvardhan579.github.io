import { render, screen } from '@testing-library/react'
import { describe, expect, it } from 'vitest'
import { Home } from '@/components/Home'
import { Project } from '@/components/Project'
import { projectsData } from '@/data/projects'
import { Spring } from '@/lib/spring'
import { filter } from '@/lib/interact'

describe('The portfolio', () => {
  it('contains one title link per project, with sound off', () => {
    const { container } = render(<Home />)
    expect(container.querySelectorAll('[data-project]')).toHaveLength(6)
    expect(screen.getByRole('button', { name: /Sound/ })).toHaveAttribute('aria-pressed', 'false')
    expect(screen.getByRole('link', { name: /Email harshvardhan1singh1/ })).toHaveAttribute(
      'href',
      'mailto:harshvardhan1singh1@gmail.com',
    )
    for (const p of projectsData) {
      expect(screen.getByText(p.title).closest('a')).toHaveAttribute('href', '/projects/' + p.slug + '/')
    }
    filter(container, 'Hardware')
    expect(screen.getByText('APILoom')).not.toBeVisible()
    expect(screen.getByText(/Pipelined Processor/)).toBeVisible()
  })

  it.each(projectsData)(
    'puts results before details and links to the next project in $slug',
    (project) => {
      const { container } = render(<Project project={project} />)
      const results = container.querySelector('#results')!
      expect(results.compareDocumentPosition(container.querySelector('.row')!)).toBe(
        Node.DOCUMENT_POSITION_FOLLOWING,
      )
      expect(container.querySelector('#code') !== null).toBe(!!project.codeSnippets?.length)
      expect(container.querySelector('#aiml') !== null).toBe(!!project.aiDecisions?.length)
      const next = projectsData[(projectsData.indexOf(project) + 1) % projectsData.length]
      expect(container.querySelector('.next a')).toHaveAttribute('href', '/projects/' + next.slug + '/')
      for (const button of container.querySelectorAll('button.line')) {
        expect(button).toHaveAttribute('aria-expanded', 'false')
        expect(document.getElementById(button.getAttribute('aria-controls')!)).not.toBeNull()
      }
    },
  )
})

it('carries velocity across reversals and settles without overshoot', () => {
  const spring = new Spring()
  spring.target = 1
  spring.step(0.08)
  expect(spring.velocity).toBeGreaterThan(0)
  const before = spring.value
  spring.target = 0
  spring.step(0.005)
  expect(spring.value).toBeGreaterThan(before)
  for (let i = 0; i < 24; i++) {
    spring.step(1 / 60)
    expect(spring.value).toBeGreaterThanOrEqual(0)
  }
  expect(spring.value).toBe(0)
})
