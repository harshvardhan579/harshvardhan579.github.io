import { notFound } from 'next/navigation'
import { contactData } from '@/data/contact'
import { getProjectBySlug, projectsData } from '@/data/projects'
import { Site } from '@/components/Site'

type Props = { params: Promise<{ slug: string }> }

export function generateStaticParams() {
  return projectsData.map(({ slug }) => ({ slug }))
}

export async function generateMetadata({ params }: Props) {
  const project = getProjectBySlug((await params).slug)
  if (!project) notFound()
  return { title: project.title + ' | ' + contactData.name, description: project.summary }
}

export default async function Project({ params }: Props) {
  const { slug } = await params
  if (!getProjectBySlug(slug)) notFound()
  return <Site initial={slug} />
}
