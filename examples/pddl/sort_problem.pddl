(define (problem sort-blocks-into-colored-containers)
    (:domain block-sort)

    (:objects
        red-block - block
        blue-block - block
        table1 - table
        blue-container - container
        red-container - container
        robot1 - robot
    )

    (:init
        (on-table red-block table1)
        (on-table blue-block table1)
        (empty robot1)
    )

    (:goal (and
        (in-container red-block red-container)
        (in-container blue-block blue-container)
    ))

    (:constraints (within 40 (and
        (in-container red-block red-container)
        (in-container blue-block blue-container)
    )))
)