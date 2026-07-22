import threading
import time

from flask import Flask
from flask_cors import CORS

from api.routes import register_routes
from core.simulation import Simulation
from core.config import SIMULATION_TIMESTEP_SECONDS

def create_app(simulation: Simulation) -> Flask:
    app = Flask(__name__)
    CORS(app)  # Allow requests from the frontend (different origin/port)

    register_routes(app, simulation)

    return app

def run_simulation_loop(simulation: Simulation, stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        loop_start = time.perf_counter()

        simulation.step(SIMULATION_TIMESTEP_SECONDS)

        elapsed = time.perf_counter() - loop_start
        sleep_duration = SIMULATION_TIMESTEP_SECONDS - elapsed

        if sleep_duration > 0:
            time.sleep(sleep_duration)
        # If the loop took longer than the timestep, continue immediately
        # (no sleep) to avoid falling further behind.

def main() -> None:
    simulation = Simulation()

    # Run the simulation loop on a background thread so it keeps advancing
    # independently of incoming HTTP requests.
    stop_event = threading.Event()
    simulation_thread = threading.Thread(
        target=run_simulation_loop,
        args=(simulation, stop_event),
        daemon=True,
    )
    simulation_thread.start()

    app = create_app(simulation)

    try:
        app.run(host="0.0.0.0", port=5050, debug=True, use_reloader=False)
        # use_reloader=False avoids starting the simulation thread twice,
        # which Flask's debug reloader would otherwise do.
    finally:
        stop_event.set()
        simulation_thread.join(timeout=1.0)

if __name__ == "__main__":
    main()
