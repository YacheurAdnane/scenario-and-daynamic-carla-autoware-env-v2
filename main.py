"""
main.py
=======
Entry point. Connects to CARLA, waits for the Autoware ego, then runs the
traffic + scenario loop and serves the dashboard.

    python3 main.py

Open http://localhost:5000

Prereqs:
  1. CARLA running on localhost:2000.
  2. Autoware + the CARLA bridge running, so the ego spawns with
     role_name == 'ego_vehicle' (see config.EGO_ROLE_NAME).
"""
import threading
import time

import carla

import config
import dashboard
from manager import ScenarioManager


def main():
    client = carla.Client(config.CARLA_HOST, config.CARLA_PORT)
    client.set_timeout(config.CARLA_TIMEOUT)

    manager = ScenarioManager(client)
    dashboard.manager_ref = manager

    threading.Thread(target=dashboard.run,
                     args=(config.DASH_HOST, config.DASH_PORT), daemon=True).start()

    print('=' * 60)
    print(' Scenario v2 dashboard:  http://localhost:%d' % config.DASH_PORT)
    print(' ' + manager.status)
    print('=' * 60)
    print("Waiting for the Autoware ego (role_name=%r)…" % config.EGO_ROLE_NAME)
    while not manager.find_ego_vehicle():
        time.sleep(1.0)
    print('Ego found (id=%d). Traffic + scenarios are live.' % manager.ego_vehicle.id)

    try:
        while True:
            if not manager.ego_vehicle or not manager.ego_vehicle.is_alive:
                manager.find_ego_vehicle()
            manager.manage()
            manager.tick_agents()
            time.sleep(config.DT)
    except KeyboardInterrupt:
        print('\nCleaning up NPCs…')
        for d in list(manager.active.values()):
            if d['vehicle'].is_alive:
                d['vehicle'].destroy()
        print('Done.')


if __name__ == '__main__':
    main()
