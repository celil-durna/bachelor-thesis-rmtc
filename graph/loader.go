package graph

import (
	"bufio"
	"fmt"
	"os"
	"strconv"
	"strings"
)

// "LoadGraphFromFile" reads a .gr file and creates a Graph object
// - lines starting with 'c' are comments and ignored -> not used in my benchmark graphs
// - the 'p' line specifies the number of nodes and edges
// - remaining lines define edges from start node u to end node v with weight w (u: index 0, v: index 1, w: index 2)
func LoadGraphFromFile(filePath string) *Graph {

	// open file for reading and if cannot be opened, return the error
	file, err := os.Open(filePath)
	if err != nil {
		fmt.Println("Error: File not found. Please check the path and try again.")
		fmt.Printf("Details: %v\n", err)
		return nil
	}
	defer file.Close() // ensure the file is closed when the function exits

	var graph *Graph // graph instance to be created from file input

	scanner := bufio.NewScanner(file) // scanner to read the file line by line

	// iterate through each line in the file
	for scanner.Scan() {

		line := strings.TrimSpace(scanner.Text()) // remove whitespaces from the line

		// ignore empty lines and comments (lines starting with 'c')
		if line == "" || strings.HasPrefix(line, "c") {
			continue
		}

		// process the line, where we get the graph size (lines starting with 'p')
		if strings.HasPrefix(line, "p") {
			parts := strings.Fields(line)            // split the line into parts by whitespaces
			numVertices, _ := strconv.Atoi(parts[2]) // get number of nodes (parts start at index 0 -> number of nodes is at index 2)
			graph = NewGraph(numVertices)            // create a new graph with the given number of nodes
			continue                                 // move to next line
		}

		// process the line, where we get an edge by start node, end node and weight (u, v, w)
		parts := strings.Fields(line)  // split the line into parts by whitespaces
		u, _ := strconv.Atoi(parts[0]) // start node
		v, _ := strconv.Atoi(parts[1]) // end node
		w, _ := strconv.Atoi(parts[2]) // edge weight

		graph.AddEdge(u, v, w) // add the edge to the graph's adjacency list
	}

	// for error while iterating through file
	if err := scanner.Err(); err != nil {
		fmt.Printf("Error while reading file: %v\n", err)
	}

	return graph
}
