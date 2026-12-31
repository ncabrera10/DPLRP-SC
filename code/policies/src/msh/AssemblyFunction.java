package msh;

import java.util.ArrayList;

import core.Route;
import core.RoutePool;
import core.Solution;

/**
 * This abstract class contains the methods and attributes that each assembly function should include.
 * 
 * @author nicolas.cabrera-malik
 *
 */
public abstract class AssemblyFunction {
	
	protected abstract Solution assembleSolution(Solution bound, ArrayList<RoutePool> pools);
	
	/**
	 * Variable that indicates the objective function of the assembler:
	 */
	public double objectiveFunction;
	
	/**
	 * Variable that indicates the objective function of the assembler, pre mip:
	 */
	public double objectiveFunctionPreMIP;
	
	/**
	 * Variable that stores the solution found by the assembler:
	 */
	public ArrayList<Route> solution;
	
	/**
	 * Variable that stores the initial solution used by the assembler:
	 */
	public ArrayList<Route> initial_solution;
	
	/**
	 * List of accepted tasks by the assembler
	 */
	public ArrayList<Integer> accepted;
	
	/**
	 * List of rejected tasks by the assembler
	 */
	public ArrayList<Integer> rejected;
	
	/**
	 * Variable that indicates if the task was accepted or rejected, after the opt procedure
	 */
	public boolean task_was_accepted;
}
