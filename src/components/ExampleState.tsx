import {
  createContext,
  useContext,
  useEffect,
  useState,
  useSyncExternalStore,
  type ReactNode,
} from 'react'

// The store belongs to the current visit, never to the server or local storage.
// A page turn briefly mounts the same example in two places.
class Session {
  snapshots = new Map<string, unknown>()
  listeners = new Set<() => void>()
  subscribe = (listener: () => void) => {
    this.listeners.add(listener)
    return () => {
      this.listeners.delete(listener)
    }
  }
  record(id: string, value: unknown) {
    this.snapshots.set(id, value)
    this.listeners.forEach((notify) => notify())
  }
}

const Examples = createContext<Session | null>(null)
export function ExampleState({ children }: { children: ReactNode }) {
  const [store] = useState(() => new Session())
  return <Examples.Provider value={store}>{children}</Examples.Provider>
}
export function useExample<T>(id: string, initial: T) {
  const store = useContext(Examples)
  const [state, set] = useState<T>(() => (store?.snapshots.get(id) as T | undefined) ?? initial)
  useEffect(() => {
    store?.record(id, state)
  }, [id, state, store])
  return [state, set] as const
}

const noop = () => () => {}
export function useReading(read: (snapshots: Map<string, unknown>) => string) {
  const store = useContext(Examples)
  return useSyncExternalStore(
    store?.subscribe ?? noop,
    () => read(store?.snapshots ?? new Map()),
    () => read(new Map()),
  )
}
