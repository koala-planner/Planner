"""A generated precondition can also guard a surviving method."""

from serializer.fond_merger import FONDMerger


def test_keep_only_referenced_method_preconditions():
    shared = "__method_precondition_fond_act__move_1of2[a,b]"
    unused = "__method_precondition_fond_act__move_2of2[a,b]"
    first = "fond_act__move_1of2[a,b]"
    second = "fond_act__move_2of2[a,b]"

    def action(*adds):
        return {
            "precond": [],
            "add_eff": {"unconditional": list(adds), "conditional": []},
            "del_eff": {"unconditional": [], "conditional": []},
        }

    # The grounder reused the first precondition for the ordinary method.
    # Reverse the outcome order to check the translator is still respected.
    raw = {
        "tasks": {"abstract": ["move[a,b]", "goto[a]"]},
        "actions": {second: action(), first: action("at[b]"),
                    shared: action(), unused: action(), "noop[]": action()},
        "methods": {
            first: {"task": "move[a,b]", "subtasks": [shared, first]},
            second: {"task": "move[a,b]", "subtasks": [unused, second]},
            "already": {"task": "goto[a]", "subtasks": [shared, "noop[]"]},
        },
    }

    merger = FONDMerger(raw)
    result = merger.run()
    merger.inject_probabilities({"move": [0.8, 0.2]})
    assert set(result["methods"]) == {"already"}
    assert set(result["actions"]) == {shared, "move[a,b]", "noop[]"}
    assert result["methods"]["already"]["subtasks"] == [shared, "noop[]"]
    assert result["actions"][shared]["probability"] == [1.0]
    move = result["actions"]["move[a,b]"]
    assert move["probability"] == [0.8, 0.2]
    assert [e["add_eff"]["unconditional"] for e in move["effects"]] == [["at[b]"], []]
