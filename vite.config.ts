import { fileURLToPath } from 'node:url';
import type { IncomingMessage } from 'node:http';
import { defineConfig, type Plugin } from 'vite';
import { StoreError, solutionStore } from './tools/solution-store';

async function readJson(req: IncomingMessage) {
  if (!req.headers['content-type']?.startsWith('application/json')) throw new StoreError(415, 'Expected JSON');
  let text = '';
  for await (const chunk of req) {
    text += chunk;
    if (text.length > 1e6) throw new StoreError(413, 'Too large');
  }
  try {
    return JSON.parse(text);
  } catch {
    throw new StoreError(400, 'Expected JSON');
  }
}

/** Lets the viewer list, save and delete the files in solutions/saved. Development server only. */
const solutions = (): Plugin => ({
  name: 'solutions',
  configureServer(server) {
    const store = solutionStore(fileURLToPath(new URL('./solutions', import.meta.url)));
    server.middlewares.use('/api/solutions', async (req, res) => {
      const reply = (status: number, body: unknown) => {
        res.statusCode = status;
        res.setHeader('Content-Type', 'application/json');
        res.end(JSON.stringify(body));
      };
      try {
        // Other websites open in the same browser must not be able to change files here.
        const { origin, host } = req.headers;
        if (origin && new URL(origin).host !== host) throw new StoreError(403, 'Wrong origin');
        const name = decodeURIComponent((req.url ?? '/').slice(1).split('?')[0]);
        if (req.method === 'GET') return reply(200, store.list());
        const body = await readJson(req);
        if (req.method === 'PUT') store.save(name, body.solution, body.expected);
        else if (req.method === 'DELETE') store.remove(name, body.expected);
        else throw new StoreError(405, 'Not supported');
        reply(200, {});
      } catch (e) {
        reply(e instanceof StoreError ? e.status : 500, { error: e instanceof Error ? e.message : String(e) });
      }
    });
  },
});

export default defineConfig({ plugins: [solutions()], build: { target: 'es2022', rollupOptions: { input: ['index.html', 'drive.html', 'tests.html'] } }, worker: { format: 'es' } });
