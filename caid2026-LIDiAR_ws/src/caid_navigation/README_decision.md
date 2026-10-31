# caid_navigation — núcleo de decisión (`nav_decision_node`)

Mapa topológico construido en vivo + exploración tipo Trémaux + flechas + Dijkstra.
`navigation_node` (capa reactiva: centrado, giros) sigue siendo del integrante de motores.
Los dos se hablan por un servicio:

```
navigation_node  --(llegué al centro de una intersección)-->  /navigation/decide  (DecideJunction.srv)
                 <--(girá a la IZQUIERDA, esperá 2 segmentos)--
```

| Archivo | Qué hace | ¿ROS? |
|---|---|---|
| `topo_map.py` | Nodos, aristas, rumbo cuantizado a 90°, Dijkstra | No |
| `explorer.py` | Política de decisión en cada intersección | No |
| `nav_decision_node.py` | Servicio + flechas + markers para RViz | Sí |
| `test/maze_sim.py` | Simulador de laberinto de grilla con islas | No |

Requisito para la capa reactiva, medido en simulación: error de giro σ ≲ 10° y error de distancia ≲ 3–5 %.
Con 8° y 3 % el mapa salió bien en 150 de 150 laberintos; con 30° por giro falla casi siempre.
