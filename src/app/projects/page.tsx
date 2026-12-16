import { Site } from '@/components/Site'
import { projectsData } from '@/data/projects'
import { contactData } from '@/data/contact'

export const metadata = {
  title: 'Work — ' + contactData.name,
  description:
    projectsData.map((p) => p.title).join(', ') + ' and earlier work by ' + contactData.name + '.',
}

export default function Projects() {
  return <Site initial="work" />
}
