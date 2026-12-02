(define (domain block-sort) ;can think of the domain name like a class name
    (:requirements :typing :durative-actions :duration-inequalities) ; helper libraries - typing = can define types, durative-actions/durative inequalities = can define actions that take time

    (:types ;all variable declarations are defined in the type section
        block - object ;object is the most general type, block is a subtype of object
        robot - object
        table - object
        container - object
    )
    (:predicates ;predicates can be thought of as functions that return whether or not a condition is true
        (on-table ?b - block ?t - table) ;true <=> block b is on table t
        (in-container ?b - block ?c - container) ;true <=> block b is in container c
        (holding ?r - robot ?b - block) ;true <=> the robot is holding block b
        (empty ?r - robot) ;true <=> the robot is not holding anything
    )
    
    ;uncontrollable - defines this action's time constraints as environmental, not decided by us
    (:durative-action pick-up-from-table
        :parameters (?r - robot ?b - block ?t - table) ;table, block, and robot are all involved in picking up 
        :duration (and (<= ?duration 15) (>= ?duration 5)) ;STNU will assume the action can take anywhere from 5, 15s to be performed - NOT decided by us
        :condition (and ;the following must be true for the action to be performed
        (at start (on-table ?b ?t)) ;the block must be on the table at the start of the action
        (at start (empty ?r)) ;the robot must be empty at the start of the action
        )
        :effect (and ;the following will be true after the action is performed
        (at start (not (on-table ?b ?t))) ;the block is no longer on the table at the start of the action
        (at start (not (empty ?r))) ;the robot is no longer empty at the start of the action
        (at end (holding ?r ?b)) ;the robot is holding the block at the end of the action
        )
     )
     ;uncontrollable
     (:durative-action place-in-container
         :parameters (?r - robot ?b - block ?c - container)
         :duration (and (<= ?duration 15) (>= ?duration 5)) 
         :condition (and
             (at start (holding ?r ?b))
         )
         :effect (and
             (at end (in-container ?b ?c))
             (at end (empty ?r))
             (at start (not (holding ?r ?b)))
         )
     )

     ;uncontrollable
     (:durative-action place-on-table
         :parameters (?r - robot ?b - block ?t - table)
        :duration (and (<= ?duration 15) (>= ?duration 5)) 
        :condition (and 
            (at start (holding ?r ?b))
         )
         :effect (and 
            (at end (on-table ?b ?t))
            (at end (empty ?r))
            (at start (not (holding ?r ?b)))
         )
     )

     ;uncontrollable
     (:durative-action pick-up-from-container
        :parameters (?r - robot ?b - block ?c - container)
        :duration (and (<= ?duration 15) (>= ?duration 5)) 
        :condition (and 
             (at start (empty ?r))
             (at start (in-container ?b ?c))
         )
         :effect (and 
             (at start (not (in-container ?b ?c)))
             (at start (not (empty ?r)))
             (at end (holding ?r ?b))
         )
     )
     
     

     
)