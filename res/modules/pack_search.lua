-- Compare Unicode characters, so one typo costs one edit in any alphabet.
local function characters(text)
    local result = {}
    for char in text:gmatch("[^\128-\191][\128-\191]*") do
        result[#result + 1] = char
    end
    return result
end

-- Minimum edit distance to any substring, including adjacent transpositions.
local function near(query, text, limit)
    local previous, row = {}, {}
    for i = 0, #query do row[i] = i end
    local last
    for _, char in ipairs(characters(text)) do
        local next_row = {[0] = 0}
        for i, target in ipairs(query) do
            local cost = target == char and 0 or 1
            local edits = math.min(row[i] + 1, next_row[i-1] + 1, row[i-1] + cost)
            if i > 1 and target == last and query[i-1] == char then
                edits = math.min(edits, previous[i-2] + 1)
            end
            next_row[i] = edits
        end
        if next_row[#query] <= limit then return true end
        previous, row, last = row, next_row, char
    end
    return false
end

return function(text)
    local needle = text:lower()
    local query = characters(needle)
    local limit = math.min(2, math.floor(#query / 4))
    return function(id, title)
        id, title = id:lower(), title:lower()
        if id:find(needle, 1, true) or title:find(needle, 1, true) then
            return 2
        end
        if limit > 0 and (near(query, id, limit) or near(query, title, limit)) then
            return 1
        end
        return 0
    end
end
