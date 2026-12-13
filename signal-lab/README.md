# Signal Lab

Offline, single-operator instrumentation workspace. Python 3.12 and Node 22.12+ for builds. Install requirements.txt in a virtual environment, run npm ci and npm run build in frontend, then run python -m uvicorn backend.app:app --host 127.0.0.1 from this directory.

See docs/architecture.md and docs/acceptance.md. Phase 1 implements the seven specified algorithms from the written description. The legacy scripts and first CSV were not supplied. Compatibility with their exact conventions is unverified. All private measurements stay out of the repository.