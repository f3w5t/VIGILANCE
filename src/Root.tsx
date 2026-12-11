import { Suspense, lazy } from 'react';
import './live/live.css';

// The visible dashboard is driven by the real Python sensor, tracking, planning, and control pipeline.
const LiveApp = lazy(() => import('./LiveApp'));

export default function Root() {
  return <Suspense fallback={<main className="mode-loading" role="status">Loading VIGILANCE…</main>}>
    <LiveApp />
  </Suspense>;
}
